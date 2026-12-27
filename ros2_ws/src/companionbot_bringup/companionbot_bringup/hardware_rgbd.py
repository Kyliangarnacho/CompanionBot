"""D435 typed source metadata adapter for reviewed realsense-ros 4.56.4.

Borrow the official Metadata message/JSON, never infer device source time from
arrival. A driver frameset's equal ROS Headers prove message association only;
physical synchronization and device-to-ROS bounds require measured evidence.
"""
from __future__ import annotations
from collections import OrderedDict
import copy
import hashlib
import json
import math
from pathlib import Path
import time
import uuid


def parse_metadata(text):
    if len(text) > 16384:
        raise ValueError('oversize_device_metadata')
    data = json.loads(text)
    number = data.get('frame_number')
    timestamp = data.get('frame_timestamp')
    domain = data.get('clock_domain')
    if isinstance(number, bool) or not isinstance(number, int) or not 0 <= number < 2**64:
        raise ValueError('invalid_frame_number')
    if isinstance(timestamp, bool) or not isinstance(timestamp, (int, float)) or not math.isfinite(timestamp) or timestamp < 0:
        raise ValueError('invalid_device_timestamp')
    if domain not in ('hardware_clock', 'system_time', 'global_time'):
        raise ValueError('unknown_device_clock_domain')
    # librealsense frame.get_timestamp() is milliseconds. sensor_timestamp and
    # hw_timestamp, when present, remain diagnostic raw fields with SDK units;
    # they are not silently substituted for frame timestamp or ROS Header.
    return dict(frame_number=number, source_time_s=timestamp * .001,
                clock_domain=domain, sensor_timestamp=data.get('sensor_timestamp'),
                hw_timestamp=data.get('hw_timestamp'))


def load_calibration(path, serial, host_clock_id):
    if not path:
        return None
    source = Path(path)
    data = json.loads(source.read_text())
    if data.get('schema_version') != 1 or data.get('physical_rgbd_time_calibration_accepted') is not True:
        raise ValueError('RGB-D timing calibration not accepted')
    if data.get('camera_serial') != serial or data.get('host_clock_id') != host_clock_id:
        raise ValueError('RGB-D timing calibration device/host epoch mismatch')
    for name in ('device_anchor_s', 'device_valid_from_s', 'device_valid_until_s', 'scale',
                 'uncertainty_s', 'synchronization_bound_s'):
        if isinstance(data.get(name), bool) or not isinstance(data.get(name), (int, float)) or not math.isfinite(data[name]):
            raise ValueError('invalid RGB-D calibration field: ' + name)
    if not 0 <= data['device_valid_from_s'] <= data['device_anchor_s'] < data['device_valid_until_s']:
        raise ValueError('invalid device-time calibration interval')
    if not .99 <= data['scale'] <= 1.01 or not 0 <= data['uncertainty_s'] <= .002 or not 0 <= data['synchronization_bound_s'] <= .005:
        raise ValueError('RGB-D calibration exceeds source timing contract')
    if isinstance(data.get('ros_anchor_ns'), bool) or not isinstance(data.get('ros_anchor_ns'), int) or data['ros_anchor_ns'] < 0:
        raise ValueError('invalid ROS anchor')
    if data.get('camera_clock_domain') not in ('hardware_clock', 'system_time', 'global_time'):
        raise ValueError('invalid calibrated device clock domain')
    if not data.get('mapping_id') or not data.get('evidence_files'):
        raise ValueError('missing RGB-D mapping identity/evidence')
    for item in data['evidence_files']:
        # Evidence hashes prevent a changed file being accepted under old bounds.
        evidence = Path(item['path'])
        if not evidence.is_file() or hashlib.sha256(evidence.read_bytes()).hexdigest() != item['sha256']:
            raise ValueError('RGB-D timing evidence missing or changed')
    offset = data.get('depth_counter_minus_color', 0)
    if isinstance(offset, bool) or not isinstance(offset, int):
        raise ValueError('invalid calibrated counter relationship')
    data['depth_counter_minus_color'] = offset
    return data


def evaluate_pair(color, depth, header_ns, now_ros_ns, calibration):
    """Return the explicit reason; equal Headers alone never certify a pair."""
    if color is None or depth is None:
        return False, 'device_metadata_missing'
    if color['clock_domain'] != depth['clock_domain']:
        return False, 'device_clock_domains_differ'
    if calibration is None:
        return False, 'device_clock_and_sync_unqualified'
    c = calibration
    if color['clock_domain'] != c['camera_clock_domain']:
        return False, 'calibrated_clock_domain_changed'
    if depth['frame_number'] - color['frame_number'] != c['depth_counter_minus_color']:
        return False, 'frame_counter_pairing_mismatch'
    for sample in (color, depth):
        source = sample['source_time_s']
        if not c['device_valid_from_s'] <= source <= c['device_valid_until_s']:
            return False, 'device_epoch_or_calibration_interval_changed'
        mapped = c['ros_anchor_ns'] + (source-c['device_anchor_s']) * c['scale'] * 1e9
        if abs(header_ns-mapped) > c['uncertainty_s'] * 1e9:
            return False, 'driver_header_exceeds_measured_mapping_bound'
    if abs(color['source_time_s']-depth['source_time_s']) > c['synchronization_bound_s']:
        return False, 'device_pair_skew_exceeds_measured_bound'
    if now_ros_ns < header_ns or now_ros_ns-header_ns > 200_000_000:
        return False, 'source_future_or_stale'
    return True, 'ok_measured_device_mapping'


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
    from realsense2_camera_msgs.msg import Metadata
    from companionbot_interfaces.msg import RgbdFrameMetadata

    class Adapter(Node):
        def __init__(self):
            super().__init__('hardware_rgbd_source')
            if self.get_parameter('use_sim_time').value:
                raise RuntimeError('hardware RGB-D requires actual ROS/system time')
            self.add_on_set_parameters_callback(lambda values: SetParametersResult(
                successful=not any(p.name == 'use_sim_time' and p.value for p in values),
                reason='hardware device time cannot switch to simulation'))
            immutable = ParameterDescriptor(read_only=True)
            self.serial = self.declare_parameter('camera_serial', '', immutable).value
            if not self.serial:
                raise RuntimeError('explicit D435 serial required')
            self.clock_id = 'linux-boot:' + Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            self.calibration = load_calibration(self.declare_parameter('timing_calibration_file', '', immutable).value,
                                                self.serial, self.clock_id)
            self.epoch = uuid.uuid4().hex
            self.pending = OrderedDict()
            self.previous = {}
            self.writer = {}
            self.source_failed = ''
            self.last_emitted_ns = -1
            self.pubs = dict(color=self.create_publisher(Image, 'rgbd/color/image_raw', qos_profile_sensor_data),
                             depth=self.create_publisher(Image, 'rgbd/aligned_depth_to_color/image_raw', qos_profile_sensor_data),
                             info=self.create_publisher(CameraInfo, 'rgbd/color/camera_info', qos_profile_sensor_data),
                             metadata=self.create_publisher(RgbdFrameMetadata, 'rgbd/metadata', qos_profile_sensor_data))
            inputs = [('color', Image, 'camera/color/image_raw'),
                      ('depth', Image, 'camera/aligned_depth_to_color/image_raw'),
                      ('info', CameraInfo, 'camera/color/camera_info'),
                      ('color_metadata', Metadata, 'camera/color/metadata'),
                      ('depth_metadata', Metadata, 'camera/depth/metadata')]
            self.topics = {name: topic for name, _, topic in inputs}
            self.subs = [self.create_subscription(kind, topic, self.callback(name), qos_profile_sensor_data)
                         for name, kind, topic in inputs]
            self.timer = self.create_timer(.02, self.flush)

        def callback(self, name):
            def receive(message):
                # Jazzy rclpy MessageInfo does not expose per-message GID.
                # Audit the actual unique Graph endpoint instead; do not invent
                # a per-message identity. Changing endpoint requires restart.
                endpoints = self.get_publishers_info_by_topic(self.topics[name])
                if len(endpoints) == 1:
                    gid = bytes(endpoints[0].endpoint_gid)
                    if name in self.writer and self.writer[name] != gid:
                        self.source_failed = 'driver_writer_changed_restart_required'
                        self.pending.clear()
                    self.writer[name] = gid
                stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
                if stamp <= self.last_emitted_ns:
                    return
                if stamp not in self.pending:
                    self.pending[stamp] = dict(created=time.monotonic(), receipt=time.monotonic(), error='')
                    if len(self.pending) > 8:
                        self.pending.popitem(last=False)
                pair = self.pending[stamp]
                if name.endswith('_metadata'):
                    try:
                        parsed = parse_metadata(message.json_data)
                        old = self.previous.get(name)
                        if old and (parsed['frame_number'] <= old['frame_number'] or parsed['source_time_s'] <= old['source_time_s']):
                            self.source_failed = 'device_counter_or_time_reset_restart_required'
                        self.previous[name] = parsed
                        pair[name] = parsed
                        pair[name + '_receipt'] = time.monotonic()
                    except (ValueError, TypeError, json.JSONDecodeError) as exc:
                        pair['error'] = str(exc)
                else:
                    pair[name] = message
                self.flush()
            return receive

        def flush(self):
            for stamp, pair in list(self.pending.items()):
                if not all(name in pair for name in ('color', 'depth', 'info')):
                    if time.monotonic()-pair['created'] > .2:
                        self.pending.pop(stamp, None)
                    continue
                if not all(name in pair for name in ('color_metadata', 'depth_metadata')) and time.monotonic()-pair['created'] < .1:
                    continue
                self.pending.pop(stamp, None)
                if stamp <= self.last_emitted_ns:
                    continue
                color, depth, ci = pair['color'], pair['depth'], pair['info']
                valid, reason = evaluate_pair(pair.get('color_metadata'), pair.get('depth_metadata'), stamp,
                                              self.get_clock().now().nanoseconds, self.calibration)
                for name, topic in self.topics.items():
                    if len(self.get_publishers_info_by_topic(topic)) != 1:
                        valid, reason = False, 'nonunique_or_missing_driver_writer:' + name
                if self.source_failed or pair['error']:
                    valid, reason = False, self.source_failed or pair['error']
                aligned = color.width == depth.width and color.height == depth.height and color.header.frame_id == depth.header.frame_id
                if not aligned or ci.width != color.width or ci.height != color.height or ci.header.frame_id != color.header.frame_id:
                    valid, reason = False, 'image_alignment_or_intrinsic_association_invalid'
                if color.encoding not in ('rgb8', 'bgr8') or depth.encoding not in ('16UC1', '32FC1'):
                    valid, reason = False, 'unsupported_color_or_depth_units'
                md = RgbdFrameMetadata()
                md.header, md.depth_header = copy.deepcopy(color.header), copy.deepcopy(depth.header)
                md.contract_version, md.sensor_model = 1, 'realsense:D435:' + self.serial
                md.valid, md.reason, md.depth_aligned_to_color = valid, reason, aligned
                md.ros_time_mapping_id = self.calibration['mapping_id'] if self.calibration else 'unavailable'
                md.mapping_uncertainty_s = self.calibration['uncertainty_s'] if self.calibration else math.nan
                md.synchronization_bound_s = self.calibration['synchronization_bound_s'] if self.calibration else math.nan
                for target, name in ((md.color_source, 'color_metadata'), (md.depth_source, 'depth_metadata')):
                    source = pair.get(name)
                    target.contract_version, target.source_id, target.source_epoch = 2, 'realsense:' + self.serial, self.epoch
                    target.received_at_s, target.received_clock_domain, target.received_clock_id = pair.get(name + '_receipt', pair['receipt']), 'host_perf_counter', self.clock_id
                    target.time_semantics = 'rgbd_acquisition' if valid else 'device_frame_timestamp_unqualified'
                    if source:
                        target.has_sequence, target.sequence = True, source['frame_number']
                        # A measured fixed counter relationship defines the pair ID.
                        # The unmodified SDK metadata stays available on camera/*.
                        if name == 'depth_metadata' and valid:
                            target.sequence -= self.calibration['depth_counter_minus_color']
                        target.has_source_time, target.source_time_s = True, source['source_time_s']
                        target.clock_domain, target.clock_id = 'realsense_' + source['clock_domain'], 'realsense:' + self.serial + ':' + self.epoch
                self.pubs['color'].publish(color)
                self.pubs['depth'].publish(depth)
                self.pubs['info'].publish(ci)
                self.pubs['metadata'].publish(md)
                self.last_emitted_ns = stamp

    rclpy.init()
    node = None
    try:
        node = Adapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
