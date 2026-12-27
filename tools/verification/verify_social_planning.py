"""Finite live RGB-D -> SocialLayer -> installed Smac2D planning diagnostic.

Starts map_server, AMCL and three planner servers, without controller_server,
BT Navigator, NavigateToPose goals, navigation leases or velocity publishers.
PLANNING_MERGE is a planning-only experiment, never qualified SOCIAL motion.
All five existing destinations and all failed/unfinished requests are retained.
"""
import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from diagnostic_msgs.msg import DiagnosticArray
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from rosidl_runtime_py.convert import message_to_ordereddict
from std_srvs.srv import Empty
import yaml

from companionbot_bringup.navigation import navigation_radius
from companionbot_contracts.navigation_map import load_map_binding

ROOT = Path(__file__).resolve().parents[2]
MODES = ('BASELINE', 'SHADOW', 'PLANNING_MERGE')
GOALS = ('service_desk', 'bookshelf_west', 'bookshelf_east', 'display_area', 'entrance')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir', type=Path, required=True)
    cli.add_argument('--duration', type=float, default=20.)
    cli.add_argument('--domain-id', type=int, default=99)
    cli.add_argument('--rgbd-config', type=Path,
        default=ROOT/'models/minisegway/rgbd_foundation/config/rgbd_runtime.json')
    args = cli.parse_args()
    out = args.output_dir.resolve(); out.mkdir(parents=True, exist_ok=False)
    binding_path = ROOT/'models/minisegway/retail_navigation/results/session_20261022/maps/bookstore_bindings.json'
    binding = load_map_binding(binding_path, require_reachability=False)
    profile = ROOT/'models/minisegway/rgbd_foundation/config/rgbd_fastdds.xml'
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOG_DIR=str(out/'ros_logs'),
        ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET', FASTRTPS_DEFAULT_PROFILES_FILE=str(profile),
        OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MUJOCO_GL='egl')
    canonical = yaml.safe_load((ROOT/'ros2_ws/src/companionbot_bringup/config/nav2.yaml').read_text())
    policy = yaml.safe_load((ROOT/'ros2_ws/src/companionbot_bringup/config/social_layer.yaml').read_text())
    radius = navigation_radius(ROOT/'ros2_ws/src/companionbot_bringup/config/nav2_geometry.json')
    common = {'/**': {'ros__parameters': {'use_sim_time': True}}}
    localization = deepcopy(common)
    localization['map_server'] = deepcopy(canonical['map_server'])
    localization['map_server']['ros__parameters']['yaml_filename'] = binding['map_yaml']
    localization['amcl'] = deepcopy(canonical['amcl'])
    localization['amcl']['ros__parameters'].update(set_initial_pose=True,
        **{'initial_pose.x': 0., 'initial_pose.y': 0., 'initial_pose.yaw': 0.})
    localization_path = out/'localization.yaml'; localization_path.write_text(yaml.safe_dump(localization))
    planner_configs = {}
    for mode in MODES:
        namespace = mode.lower()
        config = deepcopy(common)
        config[f'/{namespace}/planner_server'] = deepcopy(canonical['planner_server'])
        costmap = deepcopy(canonical['global_costmap']['global_costmap']['ros__parameters'])
        costmap['robot_radius'] = radius
        costmap['map_topic'] = '/map'; costmap['static_layer']['map_topic'] = '/map'
        if mode != 'BASELINE':
            costmap['plugins'].append('social_layer')
            costmap['social_layer'] = {**policy, 'shadow': mode == 'SHADOW'}
        config[f'/{namespace}/global_costmap/global_costmap'] = {'ros__parameters': costmap}
        path = out/(namespace+'.yaml'); path.write_text(yaml.safe_dump(config))
        planner_configs[mode] = path
    rclpy.init()
    node = Node('social_live_planning_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    actions = {m: ActionClient(node, ComputePathToPose, '/'+m.lower()+'/compute_path_to_pose') for m in MODES}
    costmaps = {m: node.create_client(GetCostmap, '/'+m.lower()+'/global_costmap/get_costmap') for m in MODES}
    names = ['map_server', 'amcl', *(m.lower()+'/planner_server' for m in MODES)]
    lifecycle = {n: node.create_client(GetState, '/'+n+'/get_state') for n in names}
    nomotion = node.create_client(Empty, '/request_nomotion_update')
    rows = []; latest = {}; processes = []; handles = []; states = {}; polls = {}; next_poll = {}
    events = (out/'layer_events.jsonl').open('x')
    action_events = (out/'action_results.jsonl').open('x')

    def status(mode, msg):
        for s in msg.status:
            row = dict(experiment_mode=mode, reason=s.message, arrival_host_s=time.perf_counter(),
                status_ros_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                **{v.key: v.value for v in s.values})
            events.write(json.dumps(row)+'\n'); latest[mode] = row

    for mode in MODES[1:]:
        node.create_subscription(DiagnosticArray,
            '/'+mode.lower()+'/global_costmap/social_layer/status', lambda m, k=mode: status(k, m), 100)

    def start(name, command):
        log = (out/(name+'.txt')).open('x'); handles.append(log)
        p = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, p)); return p

    def pump():
        rclpy.spin_once(node, timeout_sec=.002)
        for name, client in lifecycle.items():
            if name in polls and polls[name].done():
                result = polls.pop(name).result(); states[name] = result.current_state.label
            if states.get(name) != 'active' and name not in polls and client.service_is_ready() and time.perf_counter() >= next_poll.get(name, 0.):
                polls[name] = client.call_async(GetState.Request()); next_poll[name] = time.perf_counter()+.5

    def drain(group):
        for mode, state in group['pending'].items():
            if 'handle' not in state and state['send'].done():
                handle = state['send'].result(); state['handle'] = handle
                state['accepted'] = handle.accepted; state['uuid'] = [int(v) for v in handle.goal_id.uuid]
                if handle.accepted: state['result_future'] = handle.get_result_async()
            if 'costmap' not in state and state['costmap_future'].done():
                msg = state['costmap_future'].result().map
                data = np.asarray(msg.data, dtype=np.uint8)
                filename = f"costmap_{group['index']}_{mode.lower()}.npz"
                np.savez_compressed(out/filename, data=data,
                    metadata=json.dumps(message_to_ordereddict(msg.metadata)))
                state['costmap'] = dict(file=filename, sha256=hashlib.sha256(data.tobytes()).hexdigest(),
                    header=message_to_ordereddict(msg.header), metadata=message_to_ordereddict(msg.metadata))
            if 'result' not in state and state.get('result_future') and state['result_future'].done():
                result = state['result_future'].result()
                state['result'] = message_to_ordereddict(result.result)
                state['action_status'] = result.status; state['result_host_s'] = time.perf_counter()
                state['layer_at_result'] = deepcopy(latest.get(mode))
                action_events.write(json.dumps(dict(destination=group['destination'], mode=mode,
                    trigger=group['trigger'], requested_host_s=group['requested_host_s'],
                    uuid=state['uuid'], action_status=state['action_status'],
                    result_host_s=state['result_host_s'], layer_at_result=state['layer_at_result'],
                    result=state['result']))+'\n')
                action_events.flush()

    summary = dict(passed=False, scope='live virtual RGB-D / AMCL / installed Smac2D pure planning',
        social_motion_qualified=False, motion_lease_requested=False, navigate_to_pose_goals=0,
        controllers_started=0, gt_read_by_runtime=False, goals_preregistered=list(GOALS), trials=[])
    inputs = [args.rgbd_config.resolve(), profile, binding_path,
        ROOT/'ros2_ws/src/companionbot_bringup/config/nav2.yaml',
        ROOT/'ros2_ws/src/companionbot_bringup/config/social_layer.yaml',
        ROOT/'ros2_ws/install/companionbot_social_navigation/lib/libcompanionbot_social_layer.so',
        *planner_configs.values(), localization_path]
    summary['inputs'] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}
    summary['registered_start'] = dict(frame='map', x=0., y=0., yaw=0.,
        semantics='same explicit known dock pose for planner comparison, never robot localization')
    summary['deadline_policy'] = 'one 20s source run, at most one request triple per distinct fresh source sequence, first five in fixed goal order'
    rosargs = ['--ros-args', '-r', '__ns:=/companionbot', '-p', 'use_sim_time:=true']
    try:
        for executable in ('person_observation', 'person_observation_recorder'):
            cmd = [str(ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception'/executable), *rosargs]
            if executable.endswith('recorder'): cmd += ['-p', 'output_file:='+str(out/'persons.jsonl')]
            start(executable, cmd)
        start('detector', [sys.executable, '-m', 'companionbot_perception.ros.rgbd_detector', *rosargs,
            '-p', 'output_file:='+str(out/'detections.jsonl')])
        start('map_server', ['/opt/ros/jazzy/lib/nav2_map_server/map_server', '--ros-args', '--params-file', str(localization_path)])
        start('amcl', ['/opt/ros/jazzy/lib/nav2_amcl/amcl', '--ros-args', '--params-file', str(localization_path)])
        for mode in MODES:
            start(mode.lower(), ['/opt/ros/jazzy/lib/nav2_planner/planner_server', '--ros-args',
                '-r', '__ns:=/'+mode.lower(), '--params-file', str(planner_configs[mode])])
        start('lifecycle_manager', ['/opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager',
            '--ros-args', '-p', 'use_sim_time:=true', '-p', 'autostart:=true',
            '-p', "node_names:=['map_server', 'amcl']", '-p', 'attempt_respawn_reconnection:=false'])
        # Nav2 bonds are namespaced with the managed server. One official
        # lifecycle manager per planner namespace keeps bond IDs/topics aligned.
        for mode in MODES:
            start('lifecycle_'+mode.lower(), ['/opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager',
                '--ros-args', '-r', '__ns:=/'+mode.lower(), '-p', 'use_sim_time:=true', '-p', 'autostart:=true',
                '-p', "node_names:=['planner_server']", '-p', 'attempt_respawn_reconnection:=false'])
        end = time.perf_counter()+25.
        while time.perf_counter() < end:
            pump()
            # Planner activation needs the actual source-time TF. Start the
            # source after perception discovery, before waiting on planners.
            if node.count_publishers('/companionbot/rgbd/detections') and node.count_subscribers('/companionbot/rgbd/persons') >= 1: break
            if any(p.poll() is not None for _, p in processes): raise RuntimeError('startup_process_exit')
        else: raise TimeoutError('perception_discovery')
        sim = start('simulation', [sys.executable, '/opt/ros/jazzy/bin/ros2', 'launch', 'companionbot_bringup',
            'spatial_simulation.launch.py', 'world:=bookstore', 'scenario:=balance', 'map_authority:=/amcl',
            'wait_for_scan_consumer:=true', 'duration_s:='+str(args.duration), 'finish_grace_s:=2.0',
            'record_truth:=true', 'rgbd_config:='+str(args.rgbd_config.resolve()), 'output_dir:='+str(out/'simulation')])
        end = time.perf_counter()+max(100., args.duration*4); seen = set(); nomotion_requested = False
        while sim.poll() is None and time.perf_counter() < end:
            pump()
            if states.get('amcl') == 'active' and nomotion.service_is_ready() and not nomotion_requested:
                nomotion.call_async(Empty.Request()); nomotion_requested = True
            for row in rows: drain(row)
            row = latest.get('PLANNING_MERGE', {})
            seq = row.get('sequence')
            if (len(rows) < len(GOALS) and row.get('reason') == 'fresh_surface' and seq not in seen
                    and all(states.get(n) == 'active' for n in names)
                    and all(c.server_is_ready() for c in actions.values())
                    and all(c.service_is_ready() for c in costmaps.values())):
                seen.add(seq); destination = GOALS[len(rows)]; target = binding['destinations'][destination]
                goal = ComputePathToPose.Goal(); goal.planner_id = 'GridBased'; goal.use_start = True
                goal.start.header.frame_id = goal.goal.header.frame_id = 'map'
                goal.start.pose.orientation.w = 1.; goal.goal.pose.position.x = target['x_m']; goal.goal.pose.position.y = target['y_m']
                goal.goal.pose.orientation.z = math.sin(target['yaw_rad']/2); goal.goal.pose.orientation.w = math.cos(target['yaw_rad']/2)
                group = dict(index=len(rows), destination=destination, trigger=deepcopy(row),
                    shadow_at_trigger=deepcopy(latest.get('SHADOW')), requested_host_s=time.perf_counter(), pending={})
                for mode in MODES:
                    group['pending'][mode] = dict(send=actions[mode].send_goal_async(goal),
                        costmap_future=costmaps[mode].call_async(GetCostmap.Request()))
                rows.append(group)
            if any(p.poll() is not None for n, p in processes if n != 'simulation'):
                raise RuntimeError('live_consumer_process_exit')
        if sim.poll() is None: raise TimeoutError('source_run_deadline')
        for _ in range(50):
            pump()
            for row in rows: drain(row)
        summary['simulation_exit_code'] = sim.returncode
        summary['lifecycle'] = states
        summary['motion_publishers'] = {t: node.count_publishers(t) for t in
            ('/cmd_vel', '/companionbot/navigation/cmd_vel')}
        summary['passed'] = (sim.returncode == 0 and all(states.get(n) == 'active' for n in names)
            and len(rows) > 0 and all(v == 0 for v in summary['motion_publishers'].values())
            and any(all('result' in s and s['action_status'] == 4 and s['result']['error_code'] == 0
                for s in g['pending'].values()) for g in rows))
    except BaseException as error:
        summary['error'] = repr(error)
        raise
    finally:
        for name, process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try: process.wait(timeout=20.)
                except subprocess.TimeoutExpired: os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=10.)
        for group in rows:
            summary['trials'].append({**{k: v for k, v in group.items() if k != 'pending'},
                'modes': {m: {k: v for k, v in s.items() if k not in
                    ('send', 'handle', 'result_future', 'costmap_future')} for m, s in group['pending'].items()}})
        summary['unexecuted_destinations'] = list(GOALS[len(rows):])
        summary['exit_codes'] = {name: p.returncode for name, p in processes}
        events.close()
        action_events.close()
        for handle in handles: handle.close()
        (out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    print(json.dumps({k: v for k, v in summary.items() if k != 'trials'}, indent=2))
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
