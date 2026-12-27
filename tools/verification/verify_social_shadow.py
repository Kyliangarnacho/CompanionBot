"""Finite real RGB-D -> typed persons -> stock Nav2 layer diagnostic.

BASELINE and SHADOW run the same AMCL/Smac/RPP/physical control graph without
acquiring any motion lease. No synthetic people, TF, sensor or velocity inputs.
This tool cannot select SOCIAL or authorize movement.
"""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid
from lifecycle_msgs.srv import GetState
from std_srvs.srv import Empty
from companionbot_interfaces.msg import PersonObservationArray
from runtime_resources import RuntimeResourceSampler

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--mode', choices=['BASELINE', 'SHADOW'], default='SHADOW')
    parser.add_argument('--duration', type=float, default=30.)
    parser.add_argument('--domain-id', type=int, default=96)
    parser.add_argument('--rgbd-config', type=Path,
        default=ROOT/'models/minisegway/rgbd_foundation/config/rgbd_runtime.json')
    parser.add_argument('--audit-perception', action='store_true')
    parser.add_argument('--inference-threads', type=int, default=2)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    rgbd = args.rgbd_config.resolve()
    profile = ROOT/'models/minisegway/rgbd_foundation/config/rgbd_fastdds.xml'
    binding = ROOT/'models/minisegway/retail_navigation/results/session_20261022/maps/bookstore_bindings.json'
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOG_DIR=str(out/'ros_logs'),
        ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET', FASTRTPS_DEFAULT_PROFILES_FILE=str(profile),
        OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MUJOCO_GL='egl')
    rclpy.init()
    node = Node('social_shadow_acceptance', parameter_overrides=[Parameter('use_sim_time', value=True)])
    rows = {'local': [], 'global': []}
    grids = {'local': [], 'global': []}
    persons = []
    handles, processes = [], []
    files = {key: (out/(key+'_status.jsonl')).open('x') for key in rows}
    def status(name, message):
        for s in message.status:
            row = dict(arrival_host_s=time.perf_counter(), ros_ns=node.get_clock().now().nanoseconds,
                status_source_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                reason=s.message, level=s.level[0] if isinstance(s.level, bytes) else int(s.level),
                **{v.key: v.value for v in s.values})
            files[name].write(json.dumps(row)+'\n')
            rows[name].append(row)
    def grid(name, message):
        data = np.asarray(message.data, dtype=np.int16)
        row = dict(arrival_host_s=time.perf_counter(), nonzero=int(np.count_nonzero(data)),
            maximum=int(data.max(initial=0)), width=message.info.width, height=message.info.height,
            frame=message.header.frame_id, sha256=hashlib.sha256(data.tobytes()).hexdigest())
        grids[name].append(row)
    for name in rows:
        node.create_subscription(DiagnosticArray, f'/{name}_costmap/social_layer/status', lambda m, n=name: status(n, m), 100)
        node.create_subscription(OccupancyGrid, f'/{name}_costmap/social_layer/surface_costs', lambda m, n=name: grid(n, m), 10)
    node.create_subscription(PersonObservationArray, '/companionbot/rgbd/persons',
        lambda m: persons.append(dict(sequence=m.source.sequence, available=m.available, reason=m.reason,
            valid=sum(p.position_valid for p in m.observations), arrival_host_s=time.perf_counter())), 10)
    nomotion = node.create_client(Empty, '/request_nomotion_update')
    lifecycle = {name: node.create_client(GetState, '/'+name+'/get_state') for name in
        ['map_server', 'amcl', 'planner_server', 'controller_server', 'bt_navigator']}
    pending, states, next_poll = {}, {}, {}
    readiness_events = []
    def start(name, command):
        handle = (out/(name+'.txt')).open('x'); handles.append(handle)
        process = subprocess.Popen(command, cwd=ROOT, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, process)); return process
    summary = dict(passed=False, mode=args.mode, scope='stationary real perception + Nav2 shadow integration',
        physical_social_navigation_accepted=False, motion_lease_requested=False, hardware_execution_ready=False)
    input_paths = [rgbd, profile, binding, ROOT/'ros2_ws/src/companionbot_bringup/config/nav2.yaml',
        ROOT/'ros2_ws/src/companionbot_bringup/config/social_layer.yaml',
        ROOT/'ros2_ws/install/companionbot_social_navigation/lib/libcompanionbot_social_layer.so',
        ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation',
        ROOT/'ros2_ws/install/companionbot_perception/lib/libcompanionbot_person_geometry.so',
        ROOT/'ros2_ws/src/companionbot_perception/native/src/person_observation_node.cpp',
        ROOT/'ros2_ws/src/companionbot_perception/native/src/person_geometry.cpp',
        ROOT/'ros2_ws/src/companionbot_perception/companionbot_perception/ros/rgbd_detector.py',
        ROOT/'ros2_ws/src/companionbot_simulation/companionbot_simulation/runtime/rgbd.py',
        ROOT/'ros2_ws/src/companionbot_simulation/companionbot_simulation/ros/rgbd_source.py',
        ROOT/json.loads(rgbd.read_text())['camera_config'], ROOT/'yolo26n.pt']
    summary['inputs'] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in input_paths}
    summary['diagnostics'] = dict(perception_events=args.audit_perception,
        inference_threads=args.inference_threads, python=sys.executable)
    sampler = RuntimeResourceSampler(out/'resources', label='social_shadow').start()
    rosargs = ['--ros-args', '-r', '__ns:=/companionbot', '-p', 'use_sim_time:=true']
    try:
        for executable in ['person_observation', 'person_observation_recorder']:
            command = [str(ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception'/executable), *rosargs]
            if executable.endswith('recorder'): command += ['-p', 'output_file:='+str(out/'persons.jsonl')]
            elif args.audit_perception: command += ['-p', 'audit_file:='+str(out/'geometry_events.jsonl')]
            start(executable, command)
        detector_command = [sys.executable, '-m', 'companionbot_perception.ros.rgbd_detector', *rosargs,
            '-p', 'output_file:='+str(out/'detections.jsonl'), '-p', 'inference_threads:='+str(args.inference_threads),
        ]
        if args.audit_perception:
            detector_command += ['-p', 'event_file:='+str(out/'detector_events.jsonl')]
        start('detector', detector_command)
        end = time.perf_counter()+25.
        while time.perf_counter()<end:
            rclpy.spin_once(node, timeout_sec=.05)
            if node.count_publishers('/companionbot/rgbd/detections') and node.count_subscribers('/companionbot/rgbd/persons')>=2: break
            if any(p.poll() is not None for _, p in processes): raise RuntimeError('consumer_startup_failed')
        else: raise TimeoutError('consumer_discovery')
        sim = start('simulation', [sys.executable, '/opt/ros/jazzy/bin/ros2', 'launch', 'companionbot_bringup',
            'retail_simulation.launch.py', 'mode:=localization', 'set_initial_pose:=true',
            'navigation_bindings:='+str(binding), 'rgbd_config:='+str(rgbd), 'social_mode:='+args.mode,
            'duration_s:='+str(args.duration), 'finish_grace_s:=2.0', 'record_truth:=true', 'output_dir:='+str(out/'simulation')])
        deadline = time.perf_counter()+max(100., args.duration*4)
        nomotion_requested = False
        while sim.poll() is None and time.perf_counter()<deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if states.get('amcl')=='active' and nomotion.service_is_ready() and not nomotion_requested:
                nomotion.call_async(Empty.Request()); nomotion_requested = True
            for name, client in lifecycle.items():
                if name in pending and pending[name].done():
                    states[name] = pending[name].result().current_state.label
                    readiness_events.append(dict(node=name,state=states[name],
                        source_ns=node.get_clock().now().nanoseconds,host_s=time.perf_counter()))
                    del pending[name]
                if (states.get(name)!='active' and name not in pending and client.service_is_ready()
                        and time.perf_counter()>=next_poll.get(name, 0.)):
                    pending[name] = client.call_async(GetState.Request())
                    next_poll[name] = time.perf_counter()+1.
            if any(p.poll() is not None for name, p in processes if name!='simulation'):
                raise RuntimeError('perception_consumer_exited')
        if sim.poll() is None: raise TimeoutError('physical_runtime_deadline')
        summary['lifecycle'] = states
        if sim.returncode: raise RuntimeError('combined_runtime_failed')
        summary['passed'] = all(states.get(k)=='active' for k in lifecycle) and any(p['valid'] for p in persons)
        if args.mode=='SHADOW':
            summary['passed'] &= all(rows[k] and grids[k] for k in rows) and any(r['surface_count']!='0' for r in rows['local'])
    except BaseException as error:
        summary['error'] = repr(error)
        raise
    finally:
        for name, process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try: process.wait(timeout=20.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM); process.wait(timeout=10.)
        summary['exit_codes'] = {name: p.returncode for name, p in processes}
        summary['readiness_events'] = readiness_events
        summary['all_active_first_observed'] = next((event for index,event in enumerate(readiness_events)
            if all(any(previous['node']==name and previous['state']=='active' for previous in readiness_events[:index+1])
                   for name in lifecycle)), None)
        sampler.close()
        for file in [*files.values(), *handles]: file.close()
        for name in grids:
            (out/(name+'_grids.json')).write_text(json.dumps(grids[name], indent=2)+'\n')
            durations = [float(r['update_ms']) for r in rows[name]]
            summary[name] = dict(updates=len(rows[name]), fresh=sum(r['reason'].startswith('fresh_') for r in rows[name]),
                fresh_surface=sum(r['reason']=='fresh_surface' for r in rows[name]),
                reasons=dict(Counter(r['reason'] for r in rows[name])), nonempty_grids=sum(g['nonzero']>0 for g in grids[name]),
                update_ms_p50_p95_p99=np.percentile(durations,[50,95,99]).tolist() if durations else None,
                last_grids=grids[name][-3:])
        summary['persons'] = dict(frames=len(persons), valid_position_frames=sum(p['valid']>0 for p in persons))
        (out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    print(json.dumps(summary, indent=2))
    return 0 if summary['passed'] else 1


if __name__=='__main__': raise SystemExit(main())
