#!/usr/bin/env python3
"""Serial post-hoc review of the fixed spatial/RGB-D stability campaign.

No ROS processes, simulation, inference, or runtime configuration are started.
Exact joins reuse analyze_spatial_runtime_trace; compact evidence retains every
exception and original input hashes instead of duplicating all successful rows.
"""
from __future__ import annotations

import argparse
import gc
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.verification.analyze_spatial_runtime_trace import analyse, distribution
from tools.verification.qualify_rgbd_timeliness import consumer_facts, costmap_facts


def read_json(path):
    return json.loads(path.read_text())


def read_rows(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream if line.strip()]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def resource_facts(path):
    report = read_json(path)
    window = report['last_sample_host_s'] - report['first_sample_host_s']
    observed_cpu = sum(p.get('observed_cpu_delta_s', 0.) for p in report['processes'].values())
    return dict(path=str(path.relative_to(ROOT)), sha256=digest(path),
        observed_resource_window_s=window,
        summed_observed_process_cpu_delta_s=observed_cpu,
        summed_observed_cpu_percent_one_core=100.*observed_cpu/window if window else None,
        sampled_peak_summed_process_rss_bytes=report['sampled_peak_sum_process_rss_bytes'],
        max_live_processes=report['max_live_processes'], max_live_threads=report['max_live_threads'],
        monitor=report['monitor'], errors=report['errors'], fatal_error=report['fatal_error'],
        semantics='CPU is the sum of sampled per-process counter deltas over the full diagnostic window, including startup/shutdown and the monitor; short-lived tasks and exit tails may be missed. Reaped-child CPU is not added. Summed RSS double-counts shared pages. Not a paired added-cost or Pi5 budget certification.')


def compact_run(campaign, row):
    run = campaign / f"run_{row['index']:02d}_{row['duration_s']}s"
    runtime = read_json(run/'simulation/runtime.json')
    pipeline = read_json(run/'summary.json')
    analysis = analyse(run/'timing_trace')
    persons = read_rows(run/'persons.jsonl')
    observations = consumer_facts(persons, row['duration_s'])
    layers = costmap_facts(run, persons)
    input_files = [run/'simulation/runtime.json', run/'summary.json', run/'persons.jsonl',
                   run/'local_status.jsonl', run/'global_status.jsonl',
                   run/'simulation/sensorized_state.jsonl', run/'simulation/navigation_authority.json']
    cadence = analysis['producer_cadence']['state_publish_return']
    callback_gaps = analysis['callback_gaps']
    exceptions = analysis['unobserved_producer_frames']
    overwrite_frames = [p for p in exceptions if p['reason'] == 'producer_latest_slot_overwrite']
    publish_without_callback = [p for p in exceptions if p['reason'] == 'publish_api_return_without_callback_in_retained_reader_window']
    timeline_boot_ids = sorted({p.get('arrival_clock_id', '') for p in persons if p.get('arrival_clock_id')})
    compact = dict(index=row['index'], source_duration_s=row['duration_s'], campaign_checks=row['checks'],
        run=str(run.relative_to(ROOT)), pipeline_passed=pipeline['passed'],
        input_sha256={str(p.relative_to(ROOT)):digest(p) for p in input_files},
        trace_inputs=analysis['inputs'], arrival_clock_ids=timeline_boot_ids,
        source_history=row['source_history'], reader_window=row['reader_window'],
        runtime_counts={name:runtime[name] for name in ('control_samples', 'state_published', 'state_superseded',
                                                      'imu_published', 'scan_published', 'scan_superseded', 'pacing_slip_s')},
        trace_retention_complete=analysis['trace_retention_complete'],
        producer_events=analysis['producer_events'], callbacks=analysis['callbacks'],
        accepted=analysis['accepted'], rejected=analysis['rejected'], exact_join_count=analysis['exact_join_count'],
        source_gaps=analysis['source_gaps'], writer_identity_gaps=analysis['writer_identity_gaps'],
        unobserved_producer_frames=exceptions,
        latest_slot_overwritten_source_frames=len(overwrite_frames),
        successful_publish_api_without_reader_callback=len(publish_without_callback),
        producer_state_publish_return_cadence=cadence,
        reader_callback_host_gap_ns=distribution([p['steady_gap_ns'] for p in callback_gaps]),
        largest_reader_callback_host_intervals=sorted(callback_gaps, key=lambda p:p['steady_gap_ns'], reverse=True)[:8],
        latency_distributions=analysis['latency_distributions'],
        host_clock_alignments=analysis['host_clock_alignments'],
        executor_wall_inside_snapshot_window_ns=analysis['executor_wall_inside_snapshot_window_ns'],
        executor_handler_after_entry_ns=analysis['executor_handler_after_entry_ns'],
        watchdog_entry_source_age_ns=distribution([w['ros_source_age_ns'] for w in analysis['watchdogs'] if w['ros_source_age_ns'] is not None]),
        pacing_slip_ns=analysis['pacing_slip_ns'],
        pacing_slips=analysis['pacing_slips'], faults=analysis['faults'],
        resources=resource_facts(run/'resources/summary.json'),
        person_consumer=observations,
        costmaps=layers,
        no_motion_evidence=row['motion_authority_evidence'],
        semantics=[
            'Source gap <=120ms is the frozen contract; a missing snapshot is retained even when the resulting 40ms gap remains within contract.',
            'Publish API return is not wire delivery. Writer identities exist only for actual MessageInfo reader records.',
            'Source/host/DDS realtime domains remain separate; host clock alignment is used only inside each original run.',
            'Watchdog ROS time is sampled at handler entry, not necessarily at the later timeout condition after graph query.',
            'The spatial-output return probe follows the whole odom/TF/joints publishing method and bounds TF API completion, not Nav2 consumption.',
            'Person no-new-sample intervals are not continuous visibility-qualified misses or exact expired-TTL intervals.',
            'SHADOW does not merge social costs into master. Actual source-specific planner read age is unmeasured.',
            'Successful rows are reconstructible with the input hashes and the unchanged analyzer; all join exceptions are retained here.'])
    checks = dict(
        original_campaign_checks=all(row['checks'].values()),
        all_callbacks_exactly_joined=analysis['callbacks'] == analysis['exact_join_count'],
        accepted_matches_runtime_publications=analysis['accepted'] == runtime['state_published'],
        no_rejections=analysis['rejected'] == 0,
        no_writer_identity_gap=not analysis['writer_identity_gaps'],
        no_unexplained_publication_loss=not publish_without_callback,
        overwrite_accounting=len(overwrite_frames) == runtime['state_superseded'],
        every_other_source_exception_explained=all(p['reason'] == 'producer_latest_slot_overwrite' for p in exceptions),
        original_gap_limit=all(not p['contract_violation'] for p in analysis['source_gaps']),
        complete_trace=analysis['trace_retention_complete'],
    )
    compact['posthoc_checks'] = checks
    compact['posthoc_consistent'] = all(checks.values())
    del analysis
    gc.collect()
    return compact


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--campaign', type=Path, required=True)
    cli.add_argument('--output-dir', type=Path, required=True)
    args = cli.parse_args()
    campaign = args.campaign.resolve()
    output = args.output_dir.resolve()
    allowed = ROOT/'models/minisegway/spatial_runtime_integrity/results'
    if not campaign.is_relative_to(allowed) or not output.is_relative_to(allowed):
        cli.error('Use this engineering result directory')
    output.mkdir(parents=True, exist_ok=False)
    original = read_json(campaign/'summary.json')
    entries = []
    for row in original['runs']:
        print(json.dumps(dict(event='posthoc_begin', index=row['index'])), flush=True)
        entry = compact_run(campaign, row)
        (output/f"run_{row['index']:02d}.json").write_text(json.dumps(entry, indent=2)+'\n')
        entries.append(entry)
        print(json.dumps(dict(event='posthoc_end', index=row['index'], accepted=entry['accepted'],
            overwritten=entry['latest_slot_overwritten_source_frames'], consistent=entry['posthoc_consistent'])), flush=True)
    summary = dict(schema_version=1,
        campaign_path=str(campaign.relative_to(ROOT)), campaign_sha256=digest(campaign/'summary.json'),
        analyzer_sha256=digest(ROOT/'tools/verification/analyze_spatial_runtime_trace.py'),
        consumer_analyzer_sha256=digest(ROOT/'tools/verification/qualify_rgbd_timeliness.py'),
        summarizer_sha256=digest(Path(__file__)),
        source_windows_s=[e['source_duration_s'] for e in entries],
        source_duration_s=sum(e['source_duration_s'] for e in entries),
        control_samples=sum(e['runtime_counts']['control_samples'] for e in entries),
        source_snapshots=sum(e['source_history']['samples'] for e in entries),
        published=sum(e['runtime_counts']['state_published'] for e in entries),
        callbacks=sum(e['callbacks'] for e in entries), accepted=sum(e['accepted'] for e in entries),
        exact_join_count=sum(e['exact_join_count'] for e in entries),
        rejected=sum(e['rejected'] for e in entries),
        latest_slot_overwrites=sum(e['latest_slot_overwritten_source_frames'] for e in entries),
        writer_identity_gap_events=sum(len(e['writer_identity_gaps']) for e in entries),
        published_without_callback=sum(e['successful_publish_api_without_reader_callback'] for e in entries),
        max_observed_source_gap_ns=max(r['reader'][0]['max_accepted_gap_ns'] for r in original['runs']),
        maximum_producer_publish_host_gap_ns=max(e['producer_state_publish_return_cadence']['host_gap_ns']['maximum'] for e in entries),
        maximum_reader_callback_host_gap_ns=max(e['reader_callback_host_gap_ns']['maximum'] for e in entries),
        observed_cpu_percent_one_core_range=[min(e['resources']['summed_observed_cpu_percent_one_core'] for e in entries),
                                            max(e['resources']['summed_observed_cpu_percent_one_core'] for e in entries)],
        sampled_peak_summed_rss_bytes_range=[min(e['resources']['sampled_peak_summed_process_rss_bytes'] for e in entries),
                                            max(e['resources']['sampled_peak_summed_process_rss_bytes'] for e in entries)],
        original_campaign_passed=original['passed'], all_posthoc_consistent=all(e['posthoc_consistent'] for e in entries),
        qualification=dict(historical_a_b_resolved=False, linux_hard_realtime=False,
                           social_motion_qualified=False, per_visible_person_coverage_qualified=False,
                           actual_planner_read_age_measured=False),
        runs=[dict(index=e['index'], duration_s=e['source_duration_s'], accepted=e['accepted'],
                   published=e['runtime_counts']['state_published'], source_snapshots=e['source_history']['samples'],
                   overwritten=e['latest_slot_overwritten_source_frames'],
                   person_valid_frames=e['person_consumer']['valid_position_frames'],
                   person_valid_frame_hz=e['person_consumer']['valid_position_frame_hz'],
                   final_valid_source_s=max((p['last_source_s'] for p in e['person_consumer']['per_epoch_track']), default=None),
                   longest_no_new_position_interval_s=e['person_consumer']['longest_observed_no_valid_position_interval_s'],
                   local_fresh=e['costmaps']['local']['actual_fresh_surface_cycles'],
                   local_cycles=e['costmaps']['local']['actual_update_cycles'],
                   global_fresh=e['costmaps']['global']['actual_fresh_surface_cycles'],
                   global_cycles=e['costmaps']['global']['actual_update_cycles'],
                   resource_cpu_percent_one_core=e['resources']['summed_observed_cpu_percent_one_core'],
                   peak_summed_rss_bytes=e['resources']['sampled_peak_summed_process_rss_bytes'],
                   detail_file=f"run_{e['index']:02d}.json", posthoc_consistent=e['posthoc_consistent']) for e in entries],
        limitations=['Scalar sample/duration counts are summed across independent runs; no cross-epoch, cross-boot or cross-run timestamp subtraction is performed.',
            'The observed host graph includes software simulation, rendering, inference and diagnostics; resources do not certify Pi5/STM32 or historical added CPU budgets.',
            'No motion lease or SOCIAL master merge was requested; stationary stress is not dynamic social navigation.',
            'Passing the unchanged 120ms source contract does not imply zero snapshot loss or bounded host stall.'])
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({k:summary[k] for k in ('source_duration_s','control_samples','source_snapshots','published','accepted',
        'latest_slot_overwrites','writer_identity_gap_events','max_observed_source_gap_ns','all_posthoc_consistent')}, indent=2), flush=True)
    return 0 if summary['all_posthoc_consistent'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
