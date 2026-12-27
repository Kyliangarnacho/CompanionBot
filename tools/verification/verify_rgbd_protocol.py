"""Finite typed DDS geometry/provenance fixtures; no plant or motion authority.

Bookstore + YOLO is evaluated separately. These synthetic images deliberately
exercise impossible/corrupt input and an independently computed pitched TF.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, CameraInfo
from tf2_msgs.msg import TFMessage
from scipy.spatial.transform import Rotation
from companionbot_interfaces.msg import (
    RgbdFrameMetadata, PersonDetection, PersonDetectionArray, PersonObservationArray)
from companionbot_contracts.stamps import source_stamp


def stamp(t):
    ns = round(t * 1e9)
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--case', default='')
    parser.add_argument('--debug', action='store_true')
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = '109'
    os.environ['ROS_LOG_DIR'] = str(out / 'ros_logs')
    rclpy.init()
    node = Node('rgbd_protocol_fixture')
    qos = qos_profile_sensor_data
    pubs = {
        'color': node.create_publisher(Image, '/rgbdfixture/rgbd/color/image_raw', qos),
        'depth': node.create_publisher(Image, '/rgbdfixture/rgbd/aligned_depth_to_color/image_raw', qos),
        'info': node.create_publisher(CameraInfo, '/rgbdfixture/rgbd/color/camera_info', qos),
        'metadata': node.create_publisher(RgbdFrameMetadata, '/rgbdfixture/rgbd/metadata', qos),
        'detections': node.create_publisher(PersonDetectionArray, '/rgbdfixture/rgbd/detections', qos),
    }
    clock = node.create_publisher(Clock, '/clock', 10)
    tf = node.create_publisher(TFMessage, '/tf', 100)
    messages = []
    node.create_subscription(PersonObservationArray, '/rgbdfixture/rgbd/persons', messages.append, 100)
    executable = Path(os.environ['COMPANIONBOT_ROOT']) / 'ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation'
    records = {}
    pitch = math.radians(15)
    optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
    pitched = Rotation.from_euler('y', pitch).as_matrix() @ optical

    def spin(seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    def until(predicate, seconds=8):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)
            value = predicate()
            if value:
                return value
        raise TimeoutError('typed RGB-D fixture deadline; publisher matches=' +
                           repr({k: p.get_subscription_count() for k, p in pubs.items()}) +
                           f'; clock={clock.get_subscription_count()} tf={tf.get_subscription_count()} messages={len(messages)}')

    def transforms(t, ego=0, camera=True):
        batch = []
        for dt in (-.01, .01):
            odom = TransformStamped()
            odom.header.stamp = stamp(t + dt)
            odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
            odom.transform.translation.x = float(ego)
            odom.transform.rotation.w = 1.
            batch.append(odom)
            if camera:
                cam = TransformStamped()
                cam.header.stamp = stamp(t + dt)
                cam.header.frame_id, cam.child_frame_id = 'base_footprint', 'camera_optical_frame'
                cam.transform.translation.z = .5
                q = Rotation.from_matrix(pitched).as_quat()
                (cam.transform.rotation.x, cam.transform.rotation.y,
                 cam.transform.rotation.z, cam.transform.rotation.w) = map(float, q)
                batch.append(cam)
        tf.publish(TFMessage(transforms=batch))

    def frame(t, seq, *, epoch='fixture', z=2., units='32FC1'):
        meta = RgbdFrameMetadata()
        meta.contract_version, meta.valid, meta.depth_aligned_to_color = 1, True, True
        meta.header.stamp, meta.header.frame_id = stamp(t), 'camera_optical_frame'
        meta.depth_header = copy.deepcopy(meta.header)
        meta.color_source = source_stamp('fixture:rgbd', epoch, seq, t,
            clock_domain='mujoco_sim', clock_id='sim:' + epoch, time_semantics='rgbd_acquisition')
        meta.depth_source = copy.deepcopy(meta.color_source)
        meta.ros_time_mapping_id = 'identity:sim:' + epoch
        meta.sensor_model = 'synthetic_protocol_fixture'
        color = Image()
        color.header = copy.deepcopy(meta.header)
        color.width = color.height = 100
        color.encoding, color.step = 'rgb8', 300
        color.data = bytes(30000)
        depth = Image()
        depth.header = copy.deepcopy(meta.depth_header)
        depth.width = depth.height = 100
        depth.encoding = units
        pixels = np.full((100, 100), z * (1000 if units == '16UC1' else 1),
                         dtype=np.uint16 if units == '16UC1' else np.float32)
        depth.step, depth.data = pixels.strides[0], pixels.tobytes()
        info = CameraInfo()
        info.header = copy.deepcopy(meta.header)
        info.width = info.height = 100
        info.distortion_model = 'plumb_bob'
        info.d = [0.] * 5
        info.k = [100., 0., 50., 0., 100., 50., 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [100., 0., 50., 0., 0., 100., 50., 0., 0., 0., 1., 0.]
        d = PersonDetectionArray()
        d.header, d.source = copy.deepcopy(meta.header), copy.deepcopy(meta.color_source)
        d.width = d.height = 100
        d.valid = True
        d.detections = [PersonDetection(track_id=1, confidence=.9,
            x_min=25., x_max=75., y_min=10., y_max=90.)]
        return dict(color=color, depth=depth, info=info, metadata=meta, detections=d)

    def send(parts, *, missing=None, tf_enabled=True, ego=0):
        t = parts['metadata'].color_source.source_time_s
        clock.publish(Clock(clock=stamp(t)))
        spin(.04)
        if tf_enabled:
            transforms(t, ego)
        spin(.025)
        for label, pub in pubs.items():
            if label != missing:
                pub.publish(parts[label])
        spin(.06)

    def result_since(index, seq):
        return next((m for m in messages[index:] if m.source.sequence == seq and m.reason != 'source_timeout'), None)

    labels = ['pitched_geometry', 'millimeter_depth', 'invalid_depth', 'depth_boundary',
              'depth_source_mismatch', 'detection_source_mismatch', 'copied_provenance_changed',
              'missing_depth', 'tf_expired', 'stale_source', 'sequence_reset', 'epoch_reset',
              'source_changed', 'overlapping_people', 'invalid_intrinsics', 'velocity_history',
              'lost_reacquired', 'duplicate_publisher', 'source_timeout',
              'host_stale', 'host_future', 'unknown_host_clock', 'duplicate_track_id',
              'paused_clock_depth_missing', 'paused_clock_tf_missing', 'reset_latched', 'source_clock_changed']
    try:
        for label in labels:
            if args.case and label != args.case:
                continue
            messages.clear()
            log = (out / (label + '.log')).open('w')
            command = [str(executable), '--ros-args', '-r', '__ns:=/rgbdfixture', '-p', 'use_sim_time:=true']
            if args.debug:
                command += ['--log-level', 'debug']
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            duplicate = None
            try:
                until(lambda: all(pub.get_subscription_count() == 1 for pub in pubs.values())
                      and clock.get_subscription_count() > 0 and tf.get_subscription_count() > 0)
                if args.debug:
                    print('ready', label, flush=True)
                spin(.5)
                # Every independent node must first prove a valid typed exchange.
                send(frame(100., 1))
                baseline = until(lambda: result_since(0, 1))
                assert baseline.available and baseline.observations[0].position_valid
                assert not baseline.observations[0].velocity_valid
                cursor = len(messages)
                parts = frame(100.07, 2)
                expected = None
                if label == 'pitched_geometry':
                    expected_xyz = pitched @ np.array([0., -.12, 2.]) + [0., 0., .5]
                    actual = baseline.observations[0].position
                    assert np.max(np.abs(np.array([actual.x, actual.y, actual.z]) - expected_xyz)) < 1e-10
                    records[label] = {'passed': True, 'error_max_m': float(np.max(np.abs(np.array([actual.x, actual.y, actual.z]) - expected_xyz))),
                                      'pitch_rad': pitch, 'typed_output': True}
                    continue
                if label == 'millimeter_depth':
                    parts = frame(100.07, 2, units='16UC1')
                elif label == 'invalid_depth':
                    parts = frame(100.07, 2, z=0)
                    expected = 'insufficient_valid_depth'
                elif label == 'depth_boundary':
                    pixels = np.full((100, 100), 2, dtype=np.float32)
                    pixels[:, 50:] = 5
                    parts['depth'].data = pixels.tobytes()
                    expected = 'ambiguous_depth_boundary'
                elif label == 'depth_source_mismatch':
                    parts['metadata'].depth_source.source_epoch = 'different'
                    expected = 'rgbd_source_mismatch'
                elif label == 'detection_source_mismatch':
                    parts['detections'].source.source_id = 'different'
                    expected = 'detection_source_mismatch'
                elif label == 'copied_provenance_changed':
                    parts['detections'].source.received_at_s += .1
                    expected = 'detection_source_mismatch'
                elif label == 'missing_depth':
                    expected = 'depth_missing'
                elif label == 'tf_expired':
                    expected = 'tf_unavailable'
                elif label == 'stale_source':
                    expected = 'source_stale'
                elif label == 'sequence_reset':
                    parts['metadata'].color_source.sequence = parts['metadata'].depth_source.sequence = parts['detections'].source.sequence = 1
                    expected = 'sequence_or_time_reset'
                elif label == 'epoch_reset':
                    # Publish sidecar first so old epoch cached images are flushed.
                    parts = frame(100.07, 2, epoch='explicit_new_epoch')
                    pubs['metadata'].publish(parts['metadata'])
                    spin(.04)
                elif label == 'source_changed':
                    for obj in [parts['metadata'].color_source, parts['metadata'].depth_source, parts['detections'].source]:
                        obj.source_id = 'different'
                    expected = 'source_changed'
                elif label == 'overlapping_people':
                    other = copy.deepcopy(parts['detections'].detections[0])
                    other.track_id, other.x_min = 2, 35.
                    parts['detections'].detections.append(other)
                    expected = 'overlapping_detections'
                elif label == 'invalid_intrinsics':
                    parts['info'].k[0] = 0
                    expected = 'invalid_camera_info'
                elif label == 'host_stale':
                    parts['metadata'].color_source.received_at_s -= .30
                    parts['detections'].source = copy.deepcopy(parts['metadata'].color_source)
                    expected = 'host_source_stale'
                elif label == 'host_future':
                    parts['metadata'].color_source.received_at_s += 10.
                    parts['detections'].source = copy.deepcopy(parts['metadata'].color_source)
                    expected = 'host_source_future'
                elif label == 'unknown_host_clock':
                    parts['metadata'].color_source.received_clock_id = 'linux-boot:unproven-other-host'
                    parts['detections'].source = copy.deepcopy(parts['metadata'].color_source)
                    expected = 'host_clock_mapping_unavailable'
                elif label == 'duplicate_track_id':
                    other = copy.deepcopy(parts['detections'].detections[0])
                    # Non-overlapping duplicate IDs must both be rejected.
                    other.x_min, other.x_max = 77., 99.
                    parts['detections'].detections.append(other)
                    expected = 'duplicate_track_id'
                elif label == 'paused_clock_depth_missing':
                    expected = 'depth_missing'
                elif label == 'paused_clock_tf_missing':
                    expected = 'tf_unavailable'
                elif label == 'reset_latched':
                    reset = frame(100.07, 1)
                    send(reset)
                    reset_result = until(lambda: result_since(cursor, 1))
                    assert reset_result.reason == 'sequence_or_time_reset'
                    parts = frame(100.14, 3)
                    expected = 'sequence_or_time_reset'
                elif label == 'source_clock_changed':
                    parts['metadata'].color_source.clock_id = 'sim:unannounced-new-clock'
                    parts['metadata'].depth_source.clock_id = 'sim:unannounced-new-clock'
                    parts['metadata'].ros_time_mapping_id = 'identity:sim:unannounced-new-clock'
                    parts['detections'].source = copy.deepcopy(parts['metadata'].color_source)
                    expected = 'source_clock_changed'
                elif label == 'duplicate_publisher':
                    duplicate = node.create_publisher(Image, '/rgbdfixture/rgbd/color/image_raw', qos)
                    spin(.15)
                    expected = 'multiple_publishers'
                elif label == 'source_timeout':
                    until(lambda: next((m for m in messages[cursor:] if m.reason == 'source_timeout'), None))
                    records[label] = {'passed': True, 'rejection': 'source_timeout'}
                    continue
                if label in ('velocity_history', 'lost_reacquired'):
                    # Camera pitches into odom, while ego moves 0.1m/s. A fixed
                    # relative torso then has +0.1m/s odom speed, proving the
                    # implementation does not report relative image motion.
                    for seq in range(2, 7):
                        t = 100 + (seq - 1) * .07
                        send(frame(t, seq), ego=.1 * (t - 100))
                    result = until(lambda: result_since(cursor, 6))
                    person = result.observations[0]
                    assert person.velocity_valid and abs(person.velocity_odom.x - .1) < 1e-8
                    assert abs(person.velocity_odom.y) < 1e-8
                    if label == 'lost_reacquired':
                        gap = frame(100.42, 7)
                        gap['detections'].detections = []
                        send(gap, ego=.042)
                        gap = frame(100.80, 8)
                        send(gap, ego=.08)
                        result = until(lambda: result_since(cursor, 8))
                        assert result.observations[0].position_valid and not result.observations[0].velocity_valid
                    records[label] = {'passed': True, 'velocity_odom_x_m_s': float(person.velocity_odom.x),
                                      'reacquisition_velocity_unknown': label == 'lost_reacquired'}
                    continue
                if label == 'stale_source':
                    clock.publish(Clock(clock=stamp(100.5)))
                    spin(.03)
                    for name, pub in pubs.items():
                        pub.publish(parts[name])
                else:
                    send(parts, missing='depth' if label in ('missing_depth', 'paused_clock_depth_missing') else None,
                         tf_enabled=label not in ('tf_expired', 'paused_clock_tf_missing'))
                if label in ('missing_depth', 'tf_expired'):
                    clock.publish(Clock(clock=stamp(100.4)))
                seq = parts['detections'].source.sequence
                result = until(lambda: result_since(cursor, seq))
                if expected:
                    if result.available:
                        assert result.observations and all(not p.position_valid and p.reason == expected for p in result.observations), (label, result)
                    else:
                        assert result.reason == expected, (label, result.reason, expected)
                else:
                    assert result.available and result.observations[0].position_valid
                    if label == 'epoch_reset':
                        assert not result.observations[0].velocity_valid
                records[label] = {'passed': True, 'available': result.available,
                    'rejection': expected, 'observation_reasons': [p.reason for p in result.observations]}
            except Exception as error:
                records[label] = {'passed': False, 'error': repr(error)}
            finally:
                if duplicate:
                    node.destroy_publisher(duplicate)
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=8)
                log.close()
                spin(.08)
                (out / 'partial.json').write_text(json.dumps(records, indent=2) + '\n')
                print(label, records.get(label), flush=True)
        summary = {'passed': all(r['passed'] for r in records.values()), 'cases': records,
                   'scope': 'typed DDS software fixtures; no Bookstore/YOLO/hardware accuracy claim'}
        (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2))
        return 0 if summary['passed'] else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
