"""Bounded real-DDS spatial reader time-boundary witness, never motion input.

Use --expect-legacy-failure to preserve a witness before a representation fix.
The source emits integer ROS Headers; the first/second accepted pair is the
actual reader under test, not an independent probe substituted for that reader.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from companionbot_interfaces.msg import BalanceState
from verify_spatial_protocol import state, stamp

ROOT = Path(__file__).resolve().parents[2]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir', type=Path, required=True)
    cli.add_argument('--expect-legacy-failure', action='store_true')
    args = cli.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='104', ROS_LOG_DIR=str(out/'ros_logs'))
    rclpy.init()
    node = Node('social_gate0_time_fixture')
    publisher = node.create_publisher(BalanceState, '/timefixture/state/balance', qos_profile_sensor_data)
    clock = node.create_publisher(Clock, '/clock', 10)
    odometry = []
    diagnostic_stamps = []
    node.create_subscription(Odometry, '/timefixture/odom', odometry.append, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, '/timefixture/diagnostics', lambda m: diagnostic_stamps.append(
        m.header.stamp.sec*1000000000+m.header.stamp.nanosec), 10)
    results = []

    def until(predicate, seconds=8):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.01)
            if predicate(): return
        raise TimeoutError('spatial time fixture')

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end: rclpy.spin_once(node, timeout_sec=.01)

    try:
        for label, second, reject in (
                ('exact_120ms', .86, args.expect_legacy_failure),
                ('over_120ms_by_1ns', .860000001, True),
                ('reversal_1ns', .739999999, True)):
            odometry.clear()
            diagnostic_stamps.clear()
            log = (out/(label+'.txt')).open('w')
            process = subprocess.Popen([str(ROOT/'ros2_ws/install/companionbot_control/lib/companionbot_control/spatial_state'),
                '--ros-args', '-r', '__ns:=/timefixture', '-p', 'use_sim_time:=true',
                '-p', 'expected_source_id:=fixture:spatial'], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                until(lambda: (publisher.get_subscription_count()==1 and clock.get_subscription_count()>=1) or process.poll() is not None)
                assert process.poll() is None
                end = time.monotonic()+5
                while 740000000 not in diagnostic_stamps and time.monotonic()<end:
                    clock.publish(Clock(clock=stamp(.74)))
                    spin(.05)
                assert 740000000 in diagnostic_stamps, 'reader has no actual clock coverage'
                publisher.publish(state(.74, 370))
                until(lambda: bool(odometry) or process.poll() is not None)
                assert process.poll() is None and len(odometry)==1
                # An intermediate ROS clock keeps source/window and watchdog
                # comfortably inside 120 ms; only the pair gap is tested.
                clock.publish(Clock(clock=stamp(.8)))
                spin(.05)
                publisher.publish(state(second, 430))
                until(lambda: process.poll() is not None or len(odometry)==2)
                if reject:
                    assert process.poll() is not None and process.returncode!=0
                    assert len(odometry)==1
                    log.flush()
                    assert 'sequence_time_reversal_or_gap' in (out/(label+'.txt')).read_text()
                else:
                    assert process.poll() is None and len(odometry)==2
                results.append(dict(case=label, passed=True, expected_reject=reject,
                    first_header_ns=740000000, second_header_ns=round(second*1e9),
                    dt_ns=round(second*1e9)-740000000, odometry_count=len(odometry)))
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    process.wait(timeout=8)
                log.close()
            until(lambda: publisher.get_subscription_count()==0)
    finally:
        (out/'summary.json').write_text(json.dumps(dict(passed=len(results)==3, cases=results,
            scope='actual C++ reader/DDS boundary fixture; no plant or motion authority'), indent=2)+'\n')
        node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(results, indent=2))


if __name__=='__main__': main()
