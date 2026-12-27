"""Ten independent fixed-config Bookstore RGB-D/spatial startups; no motion.

This invokes the existing RGB-D pipeline diagnostic unchanged. It does not
activate Nav2, create another spatial publisher, or authorize physical motion.
Every result and failure is retained; the first failure stops this finite batch.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT/'models/minisegway/rgbd_foundation/config/rgbd_runtime.json'
PROFILE = ROOT/'models/minisegway/rgbd_foundation/config/rgbd_fastdds.xml'


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir', type=Path, required=True)
    cli.add_argument('--runs', type=int, default=10)
    args = cli.parse_args()
    if args.runs < 1 or args.runs > 10: raise ValueError('finite batch: 1..10')
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='94', ROS_LOG_DIR=str(out/'ros_logs'),
        FASTRTPS_DEFAULT_PROFILES_FILE=str(PROFILE), OMP_NUM_THREADS='1',
        OPENBLAS_NUM_THREADS='1', MUJOCO_GL='egl')
    paths = [CONFIG, PROFILE,
        ROOT/'tools/verification/verify_rgbd_pipeline.py',
        ROOT/'ros2_ws/install/companionbot_control/lib/companionbot_control/spatial_state',
        ROOT/'ros2_ws/install/companionbot_control/lib/libcompanionbot_spatial.so',
        ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation',
        ROOT/'ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation_recorder']

    def hashes():
        return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}

    frozen = hashes()
    result = dict(passed=False, runs=[], fixed_hashes=frozen, duration_s=30,
        domain_id=94, scope='Bookstore RGB-D + YOLO/ByteTrack + actual C++ spatial/person readers; Nav2 absent',
        hardware_execution_ready=False, motion_authority=False)
    rclpy.init()
    node = Node('social_gate0_clean_graph_probe')
    runtime_names = {'spatial_sim', 'spatial_state', 'tf_authority', 'robot_state_publisher',
        'rgbd_detector', 'person_observation', 'person_observation_recorder', 'rgbd_pipeline_acceptance'}

    def clean_graph():
        end = time.monotonic()+8
        while time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.05)
            names = node.get_node_names_and_namespaces()
            publishers = {topic: node.count_publishers(topic) for topic in
                ('/clock', '/tf', '/tf_static', '/companionbot/state/balance', '/companionbot/rgbd/persons')}
            if not any(n in runtime_names for n, _ in names) and not any(publishers.values()):
                return dict(nodes=names, publishers=publishers)
        raise RuntimeError('graph not clean: '+repr((names, publishers)))

    try:
        for index in range(1, args.runs+1):
            before = clean_graph()
            assert hashes()==frozen, 'fixed software/config changed during batch'
            run = out/f'run_{index:02d}'
            command = [sys.executable, str(ROOT/'tools/verification/verify_rgbd_pipeline.py'),
                '--duration', '30', '--domain-id', '94', '--dds-profile', str(PROFILE),
                '--config', str(CONFIG), '--output-dir', str(run)]
            with (out/f'run_{index:02d}_driver.txt').open('w') as log:
                process = subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, timeout=160)
            summary = json.loads((run/'summary.json').read_text())
            runtime = json.loads((run/'simulation/runtime.json').read_text())
            log = (run/'simulation.txt').read_text()
            reader = [json.loads(x) for x in re.findall(r'spatial_reader_summary (\{[^\n]+\})', log)]
            after = clean_graph()
            checks = dict(process_exit=process.returncode==0, pipeline=summary['passed'],
                reader_closed=len(reader)==1 and reader[0]['state']=='CLOSED' and reader[0]['rejected']==0,
                thirty_seconds=runtime['control_samples']==15000,
                no_navigation=runtime['navigation'] is None and runtime['navigation_ingress'] is None,
                no_rgbd_motion_authority=runtime['rgbd_source']['motion_authority'] is False,
                simulation_closed=runtime['state']=='CLOSED' and not runtime['error'] and not runtime['cleanup_errors'],
                no_tf_conflict='tf_multiple_authorities' not in log and 'tf_parent_conflict' not in log,
                fixed_software=hashes()==frozen)
            row=dict(index=index, passed=all(checks.values()), checks=checks, reader=reader,
                clean_graph_before=before, clean_graph_after=after,
                consumer_valid_multi_person_frames=summary.get('consumer_valid_multi_person_frames'),
                process_exit_codes=summary['process_exit_codes'])
            result['runs'].append(row)
            (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
            print(json.dumps(row), flush=True)
            if not row['passed']: raise RuntimeError('Gate0 batch failed; preserve result and stop')
        result['passed']=len(result['runs'])==10 and all(r['passed'] for r in result['runs'])
    except BaseException as error:
        result['error']=repr(error)
        raise
    finally:
        (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if result['passed'] else 1


if __name__=='__main__': raise SystemExit(main())
