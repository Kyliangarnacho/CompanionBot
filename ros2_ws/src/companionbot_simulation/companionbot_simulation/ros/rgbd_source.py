"""Standard ROS images + explicit typed acquisition metadata, no motion topics."""
import copy
import threading
import time

from sensor_msgs.msg import Image, CameraInfo
from rclpy.qos import qos_profile_sensor_data

from companionbot_interfaces.msg import RgbdFrameMetadata
from companionbot_contracts.stamps import source_stamp


class RGBDSourcePublisher:
    def __init__(self, node, source_time):
        self.node, self.source_time = node, source_time
        self.color = node.create_publisher(Image, 'rgbd/color/image_raw', qos_profile_sensor_data)
        self.depth = node.create_publisher(Image, 'rgbd/aligned_depth_to_color/image_raw', qos_profile_sensor_data)
        self.info = node.create_publisher(CameraInfo, 'rgbd/color/camera_info', qos_profile_sensor_data)
        self.metadata = node.create_publisher(RgbdFrameMetadata, 'rgbd/metadata', qos_profile_sensor_data)
        self.lock = threading.Lock()
        self.pending = None
        self.superseded = self.published = 0
        self.rows = []

    def offer(self, packet):
        # Called on private renderer worker: no DDS work or control lock held.
        with self.lock:
            self.superseded += self.pending is not None
            self.pending = packet

    def publish_pending(self):
        with self.lock:
            packet, self.pending = self.pending, None
        if packet is None:
            return
        build_begin = time.perf_counter()
        stamp = self.source_time(packet.source_time_s)
        frame_id = packet.camera['frame_id']
        def image(array, encoding, bytes_per_pixel):
            result = Image()
            result.header.stamp, result.header.frame_id = stamp, frame_id
            result.height, result.width = array.shape[:2]
            result.encoding, result.is_bigendian = encoding, False
            result.step = result.width*bytes_per_pixel
            result.data = array.tobytes()
            return result
        color = image(packet.rgb, 'rgb8', 3)
        depth = image(packet.depth_m.astype('<f4', copy=False), '32FC1', 4)
        info = CameraInfo()
        info.header = copy.deepcopy(color.header)
        info.height, info.width = packet.camera['height'], packet.camera['width']
        info.distortion_model, info.d = 'plumb_bob', packet.camera['distortion']
        k = packet.camera['K']
        info.k = [float(v) for row in k for v in row]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [k[0][0], 0., k[0][2], 0., 0., k[1][1], k[1][2], 0., 0., 0., 1., 0.]
        metadata = RgbdFrameMetadata()
        metadata.header, metadata.depth_header = copy.deepcopy(color.header), copy.deepcopy(depth.header)
        metadata.contract_version = 1
        metadata.color_source = source_stamp('mujoco:rgbd', packet.source_epoch, packet.sequence,
            packet.source_time_s, clock_domain='mujoco_sim', clock_id='sim:'+packet.source_epoch,
            time_semantics='rgbd_acquisition', received_at_s=packet.acquisition_host_s,
            produced_at_s=packet.read_complete_host_s, produced_clock_domain='host_perf_counter')
        metadata.depth_source = copy.deepcopy(metadata.color_source)
        metadata.ros_time_mapping_id = 'identity:sim:'+packet.source_epoch
        metadata.mapping_uncertainty_s, metadata.synchronization_bound_s = 0., 0.
        metadata.depth_aligned_to_color, metadata.valid = True, packet.sensors_valid
        metadata.reason = 'ok' if packet.sensors_valid else 'sensorized_state_invalid'
        metadata.sensor_model = 'mujoco_ideal_rgbd'
        built = time.perf_counter()
        self.color.publish(color)
        color_published = time.perf_counter()
        self.depth.publish(depth)
        depth_published = time.perf_counter()
        self.info.publish(info)
        self.metadata.publish(metadata)
        self.published += 1
        self.rows.append(dict(sequence=packet.sequence, source_time_s=packet.source_time_s,
            source_epoch=packet.source_epoch,
            build_begin_host_s=build_begin, messages_built_host_s=built,
            color_published_host_s=color_published, depth_published_host_s=depth_published,
            acquisition_host_s=packet.acquisition_host_s, publication_host_s=time.perf_counter(),
            acquisition_to_publication_s=time.perf_counter()-packet.acquisition_host_s))

    def snapshot(self):
        return dict(published=self.published, superseded=self.superseded, motion_authority=False,
                    source='mujoco_ideal_rgbd', depth_encoding='32FC1', depth_unit_m=1.)
