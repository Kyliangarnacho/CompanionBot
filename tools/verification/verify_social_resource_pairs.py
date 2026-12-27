"""Run the preregistered stationary full-graph CPU pairs, preserving every run.

This diagnostic never selects SOCIAL or requests motion. Run serially, without
builds or other simulations. 100% CPU means one logical core, not a whole host.
"""
import argparse
import hashlib
import json
import os
import signal
from pathlib import Path
import subprocess
import sys
import time

from analyze_rgbd_performance import resource_analysis

ROOT = Path(__file__).resolve().parents[2]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir', required=True, type=Path)
    cli.add_argument('--registration', required=True, type=Path)
    args = cli.parse_args()
    registration = json.loads(args.registration.read_text())['cpu_preregistered_pairs']
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    report = dict(registration_sha256=hashlib.sha256(args.registration.read_bytes()).hexdigest(),
        registration=registration, runs=[], pairs=[], passed=False,
        previous_10_05165pp_FAIL_preserved=True, physical_social_acceptance=False)
    target = out/'summary.json'
    for i, mode in enumerate(registration['order']):
        run = out/(str(i+1)+'_'+mode.lower())
        argv = [sys.executable, str(ROOT/'tools/verification/verify_social_shadow.py'),
            '--output-dir', str(run), '--mode', mode, '--duration', str(registration['duration_s_each']),
            '--domain-id', str(130+i)]
        print(json.dumps(dict(event='start', index=i+1, mode=mode)), flush=True)
        timed_out = False
        with (out/(str(i+1)+'_driver.txt')).open('x') as log:
            process = subprocess.Popen(argv, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            try:
                returncode = process.wait(timeout=180)
            except subprocess.TimeoutExpired:
                timed_out = True
                process.send_signal(signal.SIGINT)
                try:
                    returncode = process.wait(timeout=60)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    returncode = process.wait(timeout=10)
        raw = json.loads((run/'summary.json').read_text()) if (run/'summary.json').is_file() else {}
        runtime_path = run/'simulation/runtime.json'
        runtime = json.loads(runtime_path.read_text()) if runtime_path.is_file() else {}
        actual_duration = runtime.get('control_samples', 0)*runtime.get('controller_dt_s', 0)
        complete = (returncode == 0 and not timed_out and raw.get('passed', False)
            and runtime.get('state') == 'CLOSED' and not runtime.get('error')
            and abs(actual_duration-registration['duration_s_each']) <= 1e-9)
        resources_path = run/'resources/summary.json'
        resources = resource_analysis(json.loads(resources_path.read_text()) if resources_path.is_file() else None,
                                      run/'resources/samples.jsonl')
        entry = dict(index=i+1, mode=mode, path=str(run), exit_code=returncode, timed_out=timed_out,
                     complete=complete, raw_summary_passed=raw.get('passed'),
                     runtime_state=runtime.get('state'), runtime_error=runtime.get('error'),
                     actual_source_duration_s=actual_duration, diagnostics=raw.get('diagnostics'),
                     inputs=raw.get('inputs'), resources=resources)
        report['runs'].append(entry)
        target.write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(dict(event='complete', index=i+1, complete=entry['complete'])), flush=True)
        if not complete:
            report['stopped_reason'] = 'incomplete_run_requires_investigation_before_any_further_pair'
            target.write_text(json.dumps(report, indent=2)+'\n')
            return 1
    for i in range(0, len(report['runs']), 2):
        pair = report['runs'][i:i+2]
        baseline = next(r for r in pair if r['mode'] == 'BASELINE')
        shadow = next(r for r in pair if r['mode'] == 'SHADOW')
        def cpu(run):
            return run['resources'].get('observed_tree_cpu_percent_over_shared_window')
        delta = cpu(shadow)-cpu(baseline) if cpu(shadow) is not None and cpu(baseline) is not None else None
        identical = (baseline['inputs'] == shadow['inputs'] and baseline['inputs'] is not None
                     and baseline['diagnostics'] == shadow['diagnostics'])
        report['pairs'].append(dict(pair=i//2+1, cpu_delta_one_core_percentage_points=delta,
            same_inputs=identical, passed=bool(delta is not None and delta <= registration['budget_one_core_percentage_points']
                and identical and all(r['complete'] for r in pair))))
    deltas = [p['cpu_delta_one_core_percentage_points'] for p in report['pairs']
              if p['cpu_delta_one_core_percentage_points'] is not None]
    report['cpu_delta_mean_pp'] = sum(deltas)/len(deltas) if deltas else None
    report['cpu_delta_range_pp'] = [min(deltas), max(deltas)] if deltas else None
    report['passed'] = len(report['pairs']) == registration['pairs'] and all(p['passed'] for p in report['pairs'])
    report['limitations'] = ['Finite host samples, no Pi5 or GIL timing qualification.',
        'Sampler and diagnostic exports included; CPU has quantized counters and missing exit tails.',
        'Summed process RSS can double count shared pages; per-process values are retained.',
        'Every registered pair must meet the unchanged 10pp budget; no selected favourable pair.']
    target.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(dict(passed=report['passed'], pairs=report['pairs'])), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
