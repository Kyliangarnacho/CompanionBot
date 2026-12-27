#!/usr/bin/env python3
"""Finite 8/15Hz stationary SHADOW runs on one fixed dynamic encounter.

Diagnostic orchestration only. Reuses the original actual RGB/Depth, detector,
C++ geometry and Nav2 graph. No motion lease or SOCIAL merge can be requested.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime-config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=30.)
    parser.add_argument('--domain-id', type=int, default=124)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=False)
    configuration = json.loads(args.runtime_config.read_text())
    camera_path = ROOT/configuration['camera_config']
    original_camera = json.loads(camera_path.read_text())
    manifest = dict(scope=__doc__, runtime_input=str(args.runtime_config), runtime_sha256=sha(args.runtime_config),
                    original_camera=str(camera_path), camera_sha256=sha(camera_path),
                    profiles=[8,15], duration_s=args.duration, production_geometry='A',
                    ttl_s=.2, motion_lease_requested=False, runs=[])
    # Both profiles and diagnostics are fixed before either run. Retain the
    # same resolution, rendering flags, intrinsic projection and detector.
    for rate in (8,15):
        camera = dict(original_camera, frame_rate_hz=float(rate),
            cadence_basis='Pre-registered Observable Encounter V1 finite original-resolution 8/15Hz comparison')
        camera_file = output/f'camera_{rate}hz.json'
        camera_file.write_text(json.dumps(camera, indent=2)+'\n')
        runtime = dict(configuration, camera_config=str(camera_file),
                       sensor_evidence_stride=8, posthoc_surface_stride=30,
                       record_posthoc_truth=True)
        runtime_file = output/f'runtime_{rate}hz.json'
        runtime_file.write_text(json.dumps(runtime, indent=2)+'\n')
        manifest['runs'].append(dict(rate_hz=rate, runtime=str(runtime_file), runtime_sha256=sha(runtime_file),
                                     camera=str(camera_file), camera_sha256=sha(camera_file), executed=False))
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    for record in manifest['runs']:
        rate = record['rate_hz']
        run = output/f'run_{rate}hz'
        env = dict(os.environ, COMPANIONBOT_SPATIAL_TRACE_DIR=str(output/f'trace_{rate}hz'))
        command = [sys.executable, str(ROOT/'tools/verification/verify_social_shadow.py'),
                   '--output-dir', str(run), '--mode', 'SHADOW', '--duration', str(args.duration),
                   '--domain-id', str(args.domain_id+(rate==15)), '--rgbd-config', record['runtime'],
                   '--audit-perception', '--inference-threads', '2']
        with (output/f'run_{rate}hz_stdout.txt').open('x') as handle:
            result = subprocess.run(command, cwd=ROOT, env=env, stdout=handle, stderr=subprocess.STDOUT)
        summary = json.loads((run/'summary.json').read_text()) if (run/'summary.json').is_file() else {}
        record.update(executed=True, exit_code=result.returncode, graph_passed=summary.get('passed', False),
                      summary=str(run/'summary.json'), error=summary.get('error'))
        (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        # A low valid-observation count is a measurement, not permission to
        # tune or replay. A real combined runtime failure stops the campaign.
        if summary.get('error') or summary.get('exit_codes', {}).get('simulation', 1) != 0:
            manifest['stop_reason'] = 'combined_runtime_failure_preserved_no_retry'
            break
    manifest['completed_all_profiles'] = all(r['executed'] for r in manifest['runs'])
    manifest['social_motion_authorized'] = False
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print(json.dumps(manifest, indent=2))
    return 0 if manifest['completed_all_profiles'] and not manifest.get('stop_reason') else 1


if __name__ == '__main__':
    raise SystemExit(main())
