"""Typed shadow-consumer expiry fixture. Deliberately fresh producer flags cannot
make a delayed arrival eligible for RViz markers. No motion consumer exists.
"""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from visualization_msgs.msg import Marker, MarkerArray
from companionbot_interfaces.msg import PersonObservation, PersonObservationArray
from companionbot_contracts.stamps import source_stamp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = '110'
    os.environ['ROS_LOG_DIR'] = str(out / 'ros_logs')
    rclpy.init()
    node = Node('rgbd_recorder_fixture')
    pub = node.create_publisher(PersonObservationArray, '/recorderfixture/rgbd/persons', 10)
    clock = node.create_publisher(Clock, '/clock', 10)
    markers = []
    node.create_subscription(MarkerArray, '/recorderfixture/rgbd/person_markers', markers.append, 10)
    root = Path(os.environ['COMPANIONBOT_ROOT'])
    log = (out / 'consumer.log').open('w')
    path = out / 'consumed.jsonl'
    process = subprocess.Popen([str(root / 'ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation_recorder'),
        '--ros-args', '-r', '__ns:=/recorderfixture', '-p', 'use_sim_time:=true', '-p', 'output_file:=' + str(path)],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.005)

    records = {}
    try:
        deadline = time.monotonic() + 8
        while pub.get_subscription_count() != 1 and time.monotonic() < deadline:
            spin(.01)
        assert pub.get_subscription_count() == 1
        spin(.5)
        clock.publish(Clock(clock=Time(sec=100)))
        spin(.05)
        cases = [('fresh', True), ('host_stale', False), ('unknown_clock', False),
                 ('ros_stale', False), ('producer_invalid', False)]
        for i, (label, expected) in enumerate(cases, 1):
            m = PersonObservationArray()
            m.header.stamp, m.header.frame_id = Time(sec=100), 'base_footprint'
            m.source = source_stamp('fixture:rgbd', 'consumer', i, 100.,
                clock_domain='mujoco_sim', clock_id='sim:consumer', time_semantics='rgbd_acquisition')
            m.contract_version, m.available = 1, True
            p = PersonObservation(track_id=1, confidence=.9, position_valid=True)
            p.position.x = 2.
            m.observations = [p]
            if label == 'host_stale':
                m.source.received_at_s -= .3
            elif label == 'unknown_clock':
                m.source.received_clock_id = 'different-boot'
            elif label == 'ros_stale':
                m.header.stamp = Time(sec=99)
            elif label == 'producer_invalid':
                m.available, m.reason = False, 'depth_missing'
            cursor = len(markers)
            pub.publish(m)
            deadline = time.monotonic() + 3
            while len(markers) <= cursor and time.monotonic() < deadline:
                spin(.01)
            assert len(markers) > cursor
            consumed = [json.loads(line) for line in path.read_text().splitlines()]
            record = next(r for r in consumed if r['sequence'] == i)
            assert record['consumer_valid'] == expected, record
            adds = sum(p.action == Marker.ADD for p in markers[cursor].markers)
            assert adds == int(expected), (label, adds)
            records[label] = dict(passed=True, consumer_valid=record['consumer_valid'],
                                 reason=record['consumer_reason'], marker_adds=adds)
        summary = dict(passed=True, cases=records, scope='typed consumer software expiry fixtures')
        (out / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2))
        return 0
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=8)
        log.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
