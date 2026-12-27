"""Offline paired stationary BASELINE/SHADOW evidence, never a navigation input."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import numpy as np


def load(path): return json.loads(path.read_text())
def percentile(values): return np.percentile(values, [50, 95, 99]).tolist() if values else None


def run(path):
    summary = load(path/'summary.json')
    resources = load(path/'resources/summary.json')
    runtime = load(path/'simulation/runtime.json')
    physics = load(path/'simulation/frozen_result_posthoc.json')
    window = resources['last_sample_host_s']-resources['first_sample_host_s']
    nav2 = {p['comm']: dict(cpu_percent=p['cpu_percent_one_core'], peak_rss_mib=p['peak_rss_bytes']/2**20)
            for p in resources['processes'].values() if p.get('executable', '').startswith('/opt/ros/jazzy/lib/nav2_')}
    persons = [json.loads(line) for line in (path/'persons.jsonl').read_text().splitlines()]
    usable = [p for p in persons if p['consumer_valid'] and any(o['position_valid'] for o in p['observations'])]
    valid_positions = sum(sum(o['position_valid'] for o in p['observations']) for p in usable)
    result = dict(passed=summary['passed'], lifecycle=summary.get('lifecycle'),
        resource_window_s=window,
        owned_tree_observed_cpu_percent_one_common_window=sum(p['observed_cpu_delta_s'] for p in resources['processes'].values())/window*100,
        peak_summed_rss_mib=resources['sampled_peak_sum_process_rss_bytes']/2**20,
        nav2=nav2, monitor_cpu_s=resources['monitor']['total_sample_thread_cpu_s'],
        control_samples=runtime['control_samples'], authorized=runtime['navigation']['authorized'],
        commands_received=runtime['navigation_ingress']['commands_received'], controls_received=runtime['navigation_ingress']['controls_received'],
        fell=physics['longitudinal']['fell'], finite=physics['finite'],
        wheel_saturation_fraction=physics['torque_allocation']['per_wheel_saturation_fraction'],
        valid_position_frames=len(usable), valid_positions=valid_positions,
        valid_position_frames_per_source_second=len(usable)/physics['simulation_termination']['requested_duration_s'],
        valid_wall_age_p50_p95_p99_s=percentile([p['consumer_host_age_s'] for p in usable]),
        all_wall_age_p50_p95_p99_s=percentile([p['consumer_host_age_s'] for p in persons if p['consumer_host_age_s'] is not None]),
        consumer_rejections=dict(Counter(p['consumer_reason'] for p in persons if not p['consumer_valid'])),
        position_rejections=dict(Counter(o['reason'] for p in persons for o in p['observations'] if not o['position_valid'])))
    for name in ('local', 'global'):
        rows = [json.loads(line) for line in (path/(name+'_status.jsonl')).read_text().splitlines()]
        grids = load(path/(name+'_grids.json'))
        result[name] = dict(summary[name])
        result[name]['fresh_surface_cycle_fraction_including_startup_and_shutdown'] = sum(r['reason']=='fresh_surface' for r in rows)/len(rows) if rows else None
        result[name]['max_update_ms'] = max((float(r['update_ms']) for r in rows), default=None)
        result[name]['cleared_final_grid'] = bool(grids and not grids[-1]['nonzero'])
    return result, physics['history_50hz']


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--baseline', type=Path, required=True)
    cli.add_argument('--shadow', type=Path, required=True)
    cli.add_argument('--output', type=Path, required=True)
    args = cli.parse_args()
    baseline, bh = run(args.baseline)
    shadow, sh = run(args.shadow)
    encoded = lambda history: json.dumps(history, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    hb, hs = encoded(bh), encoded(sh)
    key_differences = Counter()
    if len(bh)==len(sh):
        for a, b in zip(bh, sh):
            for key in set(a)|set(b):
                if a.get(key)!=b.get(key): key_differences[key] += 1
    result = dict(scope='single paired stationary host run; not physical SOCIAL navigation or no-person acceptance',
        baseline=baseline, shadow=shadow,
        complete_control_history_exact=hb==hs,
        history_sha256=dict(baseline=hashlib.sha256(hb).hexdigest(), shadow=hashlib.sha256(hs).hexdigest()),
        changed_history_fields=dict(key_differences),
        input_summary_sha256={str(p/'summary.json'): hashlib.sha256((p/'summary.json').read_bytes()).hexdigest()
                             for p in (args.baseline, args.shadow)},
        limitations=['RSS sums can duplicate shared pages; process exits and short-lived tasks can be missed',
            'one pair, not a statistical speedup claim; recorded monitoring overhead included',
            'direction disabled; motion never authorized; physical social distance/collision/completion metrics unavailable',
            'cycle freshness includes startup/shutdown and is not independently visibility-qualified person coverage'],
        formal_social_motion_accepted=False)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as file: json.dump(result, file, indent=2);file.write('\n')
    print(json.dumps(result, indent=2))


if __name__=='__main__': main()
