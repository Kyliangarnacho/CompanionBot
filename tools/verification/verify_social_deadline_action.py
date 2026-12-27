"""Bounded analytic software fixture for installed Nav2's source-deadline gap.

No camera, physical actor, controller, NavigateToPose task or motion authority.
The only observation publisher is explicitly synthetic and isolated in its own
ROS domain. Exercises real PlannerServer ComputePathToPose and production Layer.
An observed counterexample passes the diagnostic and rejects SOCIAL integration.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from companionbot_interfaces.msg import PersonObservation, PersonObservationArray
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Clock
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from rosidl_runtime_py.convert import message_to_ordereddict
import yaml

ROOT = Path(__file__).resolve().parents[2]


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir', type=Path, required=True)
    cli.add_argument('--domain-id', type=int, default=106)
    args = cli.parse_args()
    out = args.output_dir.resolve(); out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOG_DIR=str(out/'ros_logs'),
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    policy = yaml.safe_load((ROOT/'ros2_ws/src/companionbot_bringup/config/social_layer.yaml').read_text())
    config = {
        '/deadline/planner_server': {'ros__parameters': {
            'use_sim_time': True, 'planner_plugins': ['GridBased'],
            'GridBased.plugin': 'nav2_smac_planner::SmacPlanner2D',
            'GridBased.cost_travel_multiplier': 2.0, 'GridBased.tolerance': 0.1,
            'GridBased.allow_unknown': False, 'GridBased.use_final_approach_orientation': False,
            'bond_heartbeat_period': 0.0}},
        '/deadline/global_costmap/global_costmap': {'ros__parameters': {
            'use_sim_time': True, 'global_frame': 'map', 'robot_base_frame': 'base_footprint',
            'update_frequency': 2.0, 'publish_frequency': 2.0, 'width': 8, 'height': 6,
            'origin_x': -4.0, 'origin_y': -3.0, 'resolution': 0.05, 'robot_radius': 0.174,
            'track_unknown_space': False, 'rolling_window': False,
            'plugins': ['static_layer', 'inflation_layer', 'social_layer'],
            'static_layer': {'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/deadline/fixture_map',
                             'map_subscribe_transient_local': True},
            'inflation_layer': {'plugin': 'nav2_costmap_2d::InflationLayer',
                                'inflation_radius': 0.35, 'cost_scaling_factor': 4.0},
            'social_layer': {
                **policy, 'shadow': False, 'observation_topic': '/deadline/fixture_persons'}}}}
    config_path = out/'parameters.yaml'; config_path.write_text(yaml.safe_dump(config))
    summary = dict(schema_version=1, scope='analytic installed ComputePathToPose Action fixture',
                   social_motion_qualified=False, controllers_started=0, motion_lease_requested=False,
                   ttl_ns=200000000, passed=False, trials=[], sources={}, limitations=[
                       'No actual RGB-D, human trajectory or physical motion is certified.',
                       '20Hz phase counterexample is in native fixture, not this 2Hz timer experiment.',
                       'NavigateToPose physical lifecycle remains gated and was not run.'])
    inputs = [config_path, ROOT/'ros2_ws/src/companionbot_social_navigation/src/social_layer.cpp',
              Path('/opt/ros/jazzy/lib/nav2_planner/planner_server'),
              Path('/opt/ros/jazzy/lib/libnav2_smac_planner_2d.so'),
              ROOT/'ros2_ws/install/companionbot_social_navigation/lib/libcompanionbot_social_layer.so']
    summary['inputs'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
    rclpy.init(); node = Node('deadline_action_fixture')
    clock = node.create_publisher(Clock, '/clock', 10)
    maps = node.create_publisher(OccupancyGrid, '/deadline/fixture_map',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    blank = OccupancyGrid(); blank.header.frame_id = 'map'
    blank.info.width = 160; blank.info.height = 120; blank.info.resolution = 0.05
    blank.info.origin.position.x = -4.0; blank.info.origin.position.y = -3.0
    blank.info.origin.orientation.w = 1.0; blank.data = [0]*(160*120)
    blank.data[100*160+80] = 100  # Independent physical obstacle at (0,2).
    persons = node.create_publisher(PersonObservationArray, '/deadline/fixture_persons', 1)
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped(); transform.header.frame_id = 'map'
    transform.child_frame_id = 'base_footprint'; transform.transform.rotation.w = 1.0
    transform.transform.translation.x = -3.0; broadcaster.sendTransform(transform)
    events = (out/'layer_events.jsonl').open('x'); statuses = []
    def status(message):
        for entry in message.status:
            row = dict(reason=entry.message, stamp_ns=stamp_ns(message.header.stamp),
                       host_s=time.monotonic(), **{p.key:p.value for p in entry.values})
            statuses.append(row); events.write(json.dumps(row)+'\n'); events.flush()
    node.create_subscription(DiagnosticArray, '/deadline/global_costmap/social_layer/status', status, 100)
    change = node.create_client(ChangeState, '/deadline/planner_server/change_state')
    action = ActionClient(node, ComputePathToPose, '/deadline/compute_path_to_pose')
    now_ns = 10_000_000_000; sequence = 0; next_map = 0.0
    def set_clock(value):
        nonlocal now_ns
        now_ns = value
        message = Clock(); message.clock.sec, message.clock.nanosec = divmod(now_ns, 10**9)
        clock.publish(message)
    def pump():
        nonlocal next_map
        if time.monotonic()>=next_map:
            maps.publish(blank); next_map = time.monotonic()+0.05
        set_clock(now_ns); rclpy.spin_once(node, timeout_sec=0.002)
    def await_future(future, seconds=5.0):
        end = time.monotonic()+seconds
        while not future.done() and time.monotonic()<end: pump()
        if not future.done(): raise TimeoutError('ROS_future_timeout')
        return future.result()
    def await_condition(predicate, seconds=5.0):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            pump()
            if predicate(): return
        raise TimeoutError('ROS_condition_timeout')
    def publish_surface(empty):
        nonlocal sequence
        set_clock(now_ns+50_000_000)
        source = now_ns-190_000_000
        message = PersonObservationArray(); message.contract_version = 1; message.available = True
        message.header.frame_id = 'map'; message.header.stamp.sec, message.header.stamp.nanosec = divmod(source, 10**9)
        message.velocity_frame_id = 'odom'
        s = message.source; s.contract_version = 2; s.source_id = 'analytic_deadline_fixture'
        s.source_epoch = 'diagnostic_only'; s.has_sequence = True; s.sequence = sequence
        s.has_source_time = True; s.source_time_s = source*1e-9; s.time_semantics = 'rgbd_acquisition'
        s.clock_domain = 'mujoco_sim'; s.clock_id = 'analytic_fixture_clock'
        s.received_clock_domain = 'host_perf_counter'
        s.received_clock_id = 'linux-boot:'+Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        s.received_at_s = time.monotonic()
        if not empty:
            p = PersonObservation(); p.track_id = 1; p.position_valid = True; p.confidence = 0.9
            p.anchor = 'visible_torso_surface'; p.position.z = 1.0
            p.position_covariance = [0.0004,0.,0.,0.,0.0004,0.,0.,0.,0.0004]
            message.observations = [p]
        summary['sources'][str(sequence)] = dict(source_ns=source, publish_host_s=time.monotonic(), empty=empty)
        persons.publish(message); sequence += 1
    def fresh_update(empty):
        reason = 'fresh_empty' if empty else 'fresh_surface'; initial = len(statuses)
        end = time.monotonic()+3.0; next_send = 0.0
        while time.monotonic()<end:
            if time.monotonic()>=next_send:
                publish_surface(empty); next_send = time.monotonic()+0.05
            pump()
            for row in statuses[initial:]:
                if row['reason']==reason: return dict(row)
        raise TimeoutError('no_'+reason)
    def plan():
        goal = ComputePathToPose.Goal(); goal.planner_id = 'GridBased'; goal.use_start = True
        goal.start.header.frame_id = goal.goal.header.frame_id = 'map'
        goal.start.pose.position.x = -3.0; goal.start.pose.orientation.w = 1.0
        goal.goal.pose.position.x = 3.0
        goal.goal.pose.orientation.z = math.sin(0.7); goal.goal.pose.orientation.w = math.cos(0.7)
        requested = time.monotonic(); handle = await_future(action.send_goal_async(goal))
        if not handle.accepted: raise RuntimeError('planning_action_rejected')
        result = await_future(handle.get_result_async())
        record = dict(uuid=[int(v) for v in handle.goal_id.uuid], requested_host_s=requested,
                      result_host_s=time.monotonic(), action_status=result.status,
                      result=message_to_ordereddict(result.result))
        if result.status!=4 or result.result.error_code!=0: raise RuntimeError('planning_action_failed')
        return record, result.result.path
    log = (out/'planner_server.txt').open('x')
    process = subprocess.Popen(['/opt/ros/jazzy/lib/nav2_planner/planner_server', '--ros-args',
        '-r', '__ns:=/deadline', '--params-file', str(config_path)], stdout=log,
        stderr=subprocess.STDOUT, start_new_session=True, cwd=ROOT)
    try:
        await_condition(lambda: change.service_is_ready() and persons.get_subscription_count()==0, 5.0)
        request = ChangeState.Request(); request.transition.id = 1
        if not await_future(change.call_async(request)).success: raise RuntimeError('configure_failed')
        request.transition.id = 3
        if not await_future(change.call_async(request)).success: raise RuntimeError('activate_failed')
        await_condition(lambda: action.server_is_ready() and persons.get_subscription_count()==1)
        fresh_update(True)
        baseline, basepath = plan(); summary['baseline'] = baseline
        for attempt in range(2):
            fresh = fresh_update(False); source = summary['sources'][fresh['sequence']]['source_ns']
            set_clock(max(now_ns, source+201_000_000))
            # Let actual DDS /clock reach server before submitting the Action.
            until = time.monotonic()+0.015
            while time.monotonic()<until: pump()
            before = len(statuses); record, path = plan()
            age = stamp_ns(path.header.stamp)-source
            diverted = min(math.hypot(p.pose.position.x,p.pose.position.y) for p in path.poses)
            row = dict(attempt=attempt, fresh_update=fresh, source_ns=source,
                       read_stamp_ns=stamp_ns(path.header.stamp), source_age_at_locked_plan_ns=age,
                       min_path_anchor_distance_m=diverted, updates_during_action=statuses[before:], action=record)
            row['counterexample'] = age>200_000_000 and diverted>0.2 and not row['updates_during_action']
            summary['trials'].append(row)
            (out/'action_trials.json').write_text(json.dumps(summary['trials'],indent=2)+'\n')
            if row['counterexample']: break
        # Allow ordinary update to clear stale social cost; fresh empty then
        # permits another real action without pretending a stale stream is valid.
        initial = len(statuses)
        await_condition(lambda: any(r['reason'] in ('source_stale','host_stale','no_valid_observation')
                                    for r in statuses[initial:]), 2.0)
        summary['expiration'] = statuses[-1]
        fresh_update(True); clear, clearpath = plan(); summary['after_clear'] = clear
        summary['cleared_path_equals_baseline'] = [p.pose for p in clearpath.poses]==[p.pose for p in basepath.poses]
        summary['goal_quaternion_exact'] = all(
            r['action']['result']['path']['poses'][-1]['pose']['orientation']==
            baseline['result']['path']['poses'][-1]['pose']['orientation'] for r in summary['trials'])
        summary['motion_publishers'] = {t:node.count_publishers(t) for t in ('/cmd_vel','/companionbot/navigation/cmd_vel')}
        summary['passed'] = (any(r['counterexample'] for r in summary['trials']) and
                             summary['cleared_path_equals_baseline'] and summary['goal_quaternion_exact'] and
                             all(v==0 for v in summary['motion_publishers'].values()))
        summary['planning_read_contract'] = 'NO-GO: cached current and master costs lack source-deadline validation at planner read'
    except BaseException as error:
        summary['error'] = repr(error)
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try: process.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=5.0)
        summary['planner_exit_code'] = process.returncode
        events.close(); log.close(); node.destroy_node(); rclpy.shutdown()
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k not in ('trials','sources','baseline','after_clear')},indent=2))
    return 0 if summary['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
