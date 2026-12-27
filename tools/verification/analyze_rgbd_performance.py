#!/usr/bin/env python3
"""Offline, clock-aware performance/resource analysis of existing RGB-D runs.

Reads raw evidence only. No simulation, GUI, detector or ROS process starts here;
no deadline/gate/acceptance tolerance is changed. Missing evidence is unavailable.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.verification.verify_spatial_foundation import control_gates


FRESHNESS_REFERENCE_S = .2


def load_json(path, default=None):
    return json.loads(Path(path).read_text()) if Path(path).is_file() else default


def iter_jsonl(path):
    if Path(path).is_file():
        with Path(path).open() as stream:
            for line in stream:
                if line.strip():
                    yield json.loads(line)


def distribution(values):
    values = list(values)
    a = np.asarray([float(v) for v in values if isinstance(v, (int,float)) and math.isfinite(v)], dtype=float)
    result = dict(count=len(a), missing_or_nonfinite=len(values)-len(a))
    if len(a):
        result.update(minimum=float(a.min()), mean=float(a.mean()),
            p50=float(np.percentile(a, 50)), p95=float(np.percentile(a, 95)),
            p99=float(np.percentile(a, 99)), maximum=float(a.max()))
    return result


def age_distribution(values):
    values = list(values)
    result = distribution(values)
    valid = [v for v in values if isinstance(v, (int,float)) and math.isfinite(v)]
    result.update(reference_budget_s=FRESHNESS_REFERENCE_S,
        negative_count=sum(v<0 for v in valid),
        over_reference_budget_count=sum(v>FRESHNESS_REFERENCE_S for v in valid))
    return result


def interval_rate(rows, time_field):
    times = [float(r[time_field]) for r in rows if isinstance(r.get(time_field), (int,float))
             and math.isfinite(r[time_field])]
    if len(times) < 2:
        return dict(available=False, samples=len(times), reason='fewer_than_two_timestamps')
    elapsed = times[-1]-times[0]
    if elapsed <= 0:
        return dict(available=False, samples=len(times), reason='nonpositive_observation_span')
    return dict(available=True, samples=len(times), first_s=times[0], last_s=times[-1],
                span_s=elapsed, intervals_per_second=(len(times)-1)/elapsed)


def fraction(numerator, denominator):
    return numerator/denominator if denominator else None


def comparable_host_age(row):
    # Independently check recorded clock identities instead of trusting a boolean
    # or subtracting the simulation source clock from host CLOCK_MONOTONIC.
    if (row.get('received_clock_domain') != 'host_perf_counter'
            or row.get('arrival_clock_domain') != 'host_perf_counter'
            or not row.get('received_clock_id')
            or row.get('received_clock_id') != row.get('arrival_clock_id')):
        return None
    acquired, arrival = row.get('acquisition_host_s'), row.get('arrival_host_s')
    if not isinstance(acquired, (int,float)) or not isinstance(arrival, (int,float)):
        return None
    return arrival-acquired


def resource_analysis(summary, samples_path):
    if summary is None:
        return dict(available=False, reason='resource_summary_missing')
    samples = list(iter_jsonl(samples_path))
    tree_cpu, rss, process_intervals = [], [], {}
    for sample in samples:
        percentages = []
        for process in sample.get('processes', []):
            p = process.get('interval_cpu_percent_one_core')
            if p is not None:
                percentages.append(p)
                process_intervals.setdefault(process['identity'], []).append(p)
        if percentages:
            tree_cpu.append(sum(percentages))
        if sample.get('sum_process_rss_bytes') is not None:
            rss.append(sample['sum_process_rss_bytes'])
    processes = {}
    for identity, process in summary.get('processes', {}).items():
        processes[identity] = {k:process.get(k) for k in ('pid','comm','executable','discovered_from',
            'observed_window_s','observed_cpu_delta_s','cpu_percent_one_core','peak_rss_bytes',
            'kernel_hwm_bytes','max_reported_threads','cpu_percent_interval_max')}
        processes[identity]['sampled_interval_cpu_percent_one_core'] = distribution(process_intervals.get(identity, []))
    window = summary.get('last_sample_host_s', 0)-summary.get('first_sample_host_s', 0)
    cpu_delta = sum(p.get('observed_cpu_delta_s', 0) for p in summary.get('processes', {}).values())
    return dict(available=True, sampled_window_s=window,
        observed_tree_cpu_delta_s=cpu_delta,
        observed_tree_cpu_percent_over_shared_window=100*cpu_delta/window if window>0 else None,
        sampled_tree_interval_cpu_percent_one_core=distribution(tree_cpu),
        sampled_tree_sum_process_rss_bytes=distribution(rss),
        sampled_peak_sum_process_rss_bytes=summary.get('sampled_peak_sum_process_rss_bytes'),
        max_live_processes=summary.get('max_live_processes'), max_live_threads=summary.get('max_live_threads'),
        processes=processes, monitor=summary.get('monitor'), errors=summary.get('errors'),
        proc_read_errors=summary.get('proc_read_errors'), capacity=summary.get('capacity'),
        limitations=[
            '100% CPU equals one logical core; counters are quantized to kernel ticks.',
            'Owned process CPU deltas exclude missed startup/exit tails and are lower bounds.',
            'Thread CPU is already included in process CPU and is not added a second time.',
            'Summed process RSS can double-count shared pages; no per-thread RSS is inferred.',
            'The acceptance probe, diagnostic file export and resource sampler are included.',
            'Host CPU/RSS and context switches do not measure GIL wait or Pi5 capability.'])


def analyze(run):
    run = Path(run).resolve()
    sim = run/'simulation'
    if not sim.is_dir():
        sim = run
    raw_summary = load_json(run/'summary.json', {})
    runtime = load_json(sim/'runtime.json', {})
    config = load_json(sim/'configuration.json', {})
    sensor_runtime = load_json(sim/'rgbd/rgbd_runtime.json', {})
    # Use the camera snapshot captured with the actual run, never today's
    # mutable canonical config (e.g. initial 15Hz vs explicit measured 8Hz).
    camera_snapshot = load_json(sim/'rgbd_model.camera_config.json', {})
    captures = load_json(sim/'rgbd/captures.json', [])
    publications = load_json(sim/'rgbd_publications.json', [])
    persons = list(iter_jsonl(run/'persons.jsonl'))
    detections = list(iter_jsonl(run/'detections.jsonl'))
    sources = load_json(run/'source_probe.json', [])
    observation_probe = load_json(run/'observation_probe.json', [])
    result = load_json(sim/'frozen_result_posthoc.json')
    timing = load_json(sim/'rgbd_physics_timing.json')
    requested_duration = config.get('scenario', {}).get('duration_s')
    completed_duration = (result or {}).get('simulation_termination', {}).get('actual_duration_s')
    observed_control_horizon = (runtime.get('control_samples',0)*runtime.get('controller_dt_s',0))
    duration = completed_duration
    if duration is None:
        # A failed 1s prefix must not masquerade as a complete 12s sample.
        duration = observed_control_horizon or None
    if not isinstance(duration, (int,float)) or duration <= 0:
        raise ValueError('actual_or_requested_source_duration_unavailable:'+str(run))
    available = [r for r in persons if r.get('available')]
    with_positions = [r for r in available if any(p.get('position_valid') for p in r.get('observations', []))]
    multi = [r for r in available if sum(p.get('position_valid',False) for p in r.get('observations', [])) >= 2]
    valid_positions = [p for r in available for p in r.get('observations', []) if p.get('position_valid')]
    def source_key(r):
        return r.get('source_epoch'), r.get('sequence')
    unique_available = {source_key(r) for r in available}
    unique_with_positions = {source_key(r) for r in with_positions}
    unique_multi = {source_key(r) for r in multi}
    rendered = sensor_runtime.get('rendered_count', len(captures))
    attempted = sensor_runtime.get('attempted_captures')
    published = runtime.get('rgbd_source', {}).get('published') if runtime.get('rgbd_source') else None
    received_counts = raw_summary.get('counts', {})
    wall_with_startup = raw_summary.get('physics_wall_including_startup_s')
    rates = dict(source_duration_s=duration,
        source_duration_semantics='completed frozen-run result' if completed_duration is not None else
            'partial observed control horizon derived from reported control_samples * controller_dt_s',
        configured_sensor_hz_from_run_snapshot=camera_snapshot.get('frame_rate_hz'),
        snapshot_attempts_per_source_second=fraction(attempted,duration) if attempted is not None else None,
        rendered_pairs_per_analyzed_source_second=rendered/duration,
        rendered_pairs_observed_host_span=interval_rate(captures,'read_complete_host_s'),
        published_pairs_per_analyzed_source_second=fraction(published,duration) if published is not None else None,
        published_pairs_observed_host_span=interval_rate(publications,'publication_host_s'),
        detector_processed_frames_per_analyzed_source_second=len(detections)/duration,
        typed_emissions_per_analyzed_source_second=len(persons)/duration,
        unique_available_frames_per_analyzed_source_second=len(unique_available)/duration,
        unique_valid_position_frames_per_analyzed_source_second=len(unique_with_positions)/duration,
        unique_valid_multi_person_frames_per_analyzed_source_second=len(unique_multi)/duration,
        valid_person_positions_per_analyzed_source_second=len(valid_positions)/duration,
        recorder_emissions_observed_host_span=interval_rate(persons,'arrival_host_s'),
        available_recorder_emissions_observed_host_span=interval_rate(available,'arrival_host_s'),
        probe_counts=received_counts,
        probe_counts_per_analyzed_source_second={k:v/duration for k,v in received_counts.items()},
        probe_counts_per_launch_wall_including_startup_and_drain_second={
            k:v/wall_with_startup for k,v in received_counts.items()} if wall_with_startup else {},
        semantics='Emission Hz includes failure/watchdog messages; valid-frame Hz uses unique epoch/sequence and valid positions.')
    host_all = [comparable_host_age(r) for r in persons]
    age = dict(
        source_age_at_geometry_emission_s=age_distribution(r.get('source_age_s') for r in persons),
        available_source_age_at_geometry_emission_s=age_distribution(r.get('source_age_s') for r in available),
        valid_position_source_age_at_geometry_emission_s=age_distribution(r.get('source_age_s') for r in with_positions),
        acquisition_to_recorder_arrival_host_s=age_distribution(host_all),
        available_acquisition_to_recorder_arrival_host_s=age_distribution(comparable_host_age(r) for r in available),
        valid_position_acquisition_to_recorder_arrival_host_s=age_distribution(comparable_host_age(r) for r in with_positions),
        host_age_unavailable_due_to_clock_or_field_coverage=sum(v is None for v in host_all),
        source_probe_age_s=age_distribution(r.get('source_age_s') for r in observation_probe),
        limitation='ROS source-age is computed at geometry emission; host age includes actual recorder delivery. They are not interchangeable.')
    stages = {}
    for key in ('snapshot_wall_s','snapshot_cpu_s','queue_age_s','acquisition_to_ready_s',
                'renderer_thread_cpu_s','scene_update_s','color_render_s','depth_render_s',
                'pair_render_s','posthoc_surface_export_wall_s','posthoc_surface_export_thread_cpu_s'):
        stages[key] = distribution(r[key] for r in captures if key in r)
    stages['acquisition_to_publication_s'] = distribution(r.get('acquisition_to_publication_s') for r in publications)
    stages['detector_inference_wall_s'] = distribution(r['ready_host_s']-r['inference_begin_host_s']
        for r in detections if 'ready_host_s' in r and 'inference_begin_host_s' in r)
    stages['detector_input_queue_wall_s'] = distribution(r['inference_begin_host_s']-r['image_arrival_host_s']
        for r in detections if 'inference_begin_host_s' in r and 'image_arrival_host_s' in r)
    if timing is not None:
        physics_timing = dict(timing, available=bool(timing.get('complete_boundary_coverage')))
    else:
        physics_timing = dict(available=False, reason='exact_physics_boundary_timing_missing',
            approximate_observed_capture_span=None)
        if len(captures) >= 2:
            source_span = captures[-1]['source_time_s']-captures[0]['source_time_s']
            host_span = captures[-1]['acquisition_host_s']-captures[0]['acquisition_host_s']
            physics_timing['approximate_observed_capture_span'] = dict(
                source_elapsed_s=source_span, host_elapsed_s=host_span,
                observed_span_real_time_factor=source_span/host_span if host_span>0 else None,
                limitation='Only the first/last rendered acquisitions are covered; not a full physics timing window.')
    physics_timing['launch_wall_including_startup_and_drain_s'] = wall_with_startup
    physics_timing['launch_effective_rtf_including_startup_and_drain'] = duration/wall_with_startup if wall_with_startup else None
    physics_timing['pacing_slip_s'] = runtime.get('pacing_slip_s')
    physics_timing['runtime_state'] = runtime.get('state')
    physics_timing['runtime_error'] = runtime.get('error')
    physics_timing['control_samples'] = runtime.get('control_samples')
    physics_timing['cleanup_errors'] = runtime.get('cleanup_errors')
    control = dict(available=False, reason='frozen_result_missing')
    if result is not None:
        control = control_gates(result,duration)
        control['available'] = True
        history = result.get('history_50hz', [])
        control['history_samples'] = len(history)
        control['history_canonical_json_sha256'] = hashlib.sha256(json.dumps(history,
            sort_keys=True,separators=(',', ':'),allow_nan=False).encode()).hexdigest()
        control['history_field_name_is_legacy'] = 'history_50hz may contain 500Hz rows; no cadence inferred from field name.'
        control['gates_source'] = 'tools/verification/verify_spatial_foundation.py:control_gates (unchanged existing criteria)'
        control['peak_actual_wheel_nm'] = result['torque_allocation'].get('actual_wheel_peak_nm')
        control['pitch_peak_GT_deg_posthoc'] = result['longitudinal'].get('pitch_peak_GT_deg')
    completion = dict(requested_duration_s=requested_duration,
        completed_duration_from_frozen_result_s=completed_duration,
        observed_control_horizon_s=observed_control_horizon,
        full_requested_duration_completed=control.get('checks',{}).get('full_duration',False),
        pipeline_summary_passed=raw_summary.get('passed'),
        pipeline_summary_error=raw_summary.get('error'),
        comparison_policy='Failed/incomplete runs remain separate and are excluded from full-run OFF/ON comparisons.')
    copied = len(captures)
    drop = dict(attempted_snapshots=attempted, rendered_pairs=rendered, capture_rows=copied,
        snapshots_superseded=sensor_runtime.get('snapshots_overwritten'),
        pending_snapshot_at_shutdown=sensor_runtime.get('pending_on_shutdown'),
        ros_published_pairs=published,
        ros_latest_slot_superseded=runtime.get('rgbd_source',{}).get('superseded') if runtime.get('rgbd_source') else None,
        probe_received_counts=received_counts,
        probe_received_count_over_published={k:fraction(received_counts[k],published)
            for k in ('color','depth','info','metadata') if k in received_counts} if published is not None else {},
        detector_final_counters=detections[-1].get('counts') if detections else None,
        typed_emissions=len(persons), unique_available_frames=len(unique_available),
        unique_valid_position_frames=len(unique_with_positions), unique_valid_multi_person_frames=len(unique_multi),
        valid_position_count=len(valid_positions),
        typed_message_reasons=dict(Counter(r.get('reason','missing') for r in persons)),
        rejected_position_reasons=dict(Counter(p.get('reason','missing') for r in persons
            for p in r.get('observations',[]) if not p.get('position_valid'))),
        limitation='Probe count ratios are count coverage, not proof of exact per-image epoch/sequence pairing.')
    if attempted is not None:
        drop['unrendered_snapshots'] = attempted-rendered
        drop['snapshot_accounting_residual'] = attempted-rendered-sensor_runtime.get('snapshots_overwritten',0)-int(sensor_runtime.get('pending_on_shutdown',False))
    checks = dict(source_header_ns_matches_source_ns=all(
        round(s['stamp_s']*1e9)==round(s['source_time_s']*1e9) for s in sources) if sources else None,
        same_color_depth_frame=all(s.get('frame_id')==s.get('depth_frame_id') for s in sources) if sources else None,
        zero_declared_source_skew=all(s.get('skew_bound_s')==0 for s in sources) if sources else None,
        acquisition_sources_observed=len(sources),
        valid_source_stamps=sum(s.get('valid',False) for s in sources),
        runtime_motion_authority=sensor_runtime.get('motion_authority'))
    artifacts = [run/'summary.json',run/'persons.jsonl',run/'source_probe.json',run/'observation_probe.json',
        sim/'runtime.json',sim/'configuration.json',sim/'rgbd_physics_timing.json',
        sim/'rgbd/captures.json',sim/'rgbd_publications.json',sim/'rgbd/rgbd_runtime.json',
        sim/'rgbd_model.camera_config.json',run/'resources/summary.json',run/'resources/samples.jsonl']
    return dict(schema_version=1, run=str(run), scope='offline analysis of preserved host/simulation evidence only',
        hardware_execution_ready=False, render_enabled=sensor_runtime.get('render_enabled'), completion=completion,
        rates=rates, ages=age, stage_timings_s=stages, drops_and_rejections=drop,
        physics=physics_timing, existing_control_gates=control, source_consistency_checks=checks,
        resources=resource_analysis(load_json(run/'resources/summary.json'),run/'resources/samples.jsonl'),
        input_artifacts={str(p.relative_to(run)):'present' if p.is_file() else 'unavailable' for p in artifacts},
        limitations=[
            'No simulation or hardware is executed by this analysis tool.',
            'No timestamp substitution, missing-data zero filling or gate relaxation is performed.',
            'Reference 0.2s age budget is reported at each actual measurement boundary separately.',
            'Initial and failed runs remain independent evidence; run-time camera snapshots determine their configured Hz.',
            'Resource and rendering export costs include diagnostic consumers and cannot establish Pi5/D435 capability.'])


def compare(analyses):
    result = dict(scope='comparison of independent preserved RGB-D runs; no pooled PASS', runs=[])
    for analysis in analyses:
        c, p = analysis['existing_control_gates'], analysis['physics']
        result['runs'].append(dict(run=analysis['run'],render_enabled=analysis['render_enabled'],
            completion=analysis['completion'],
            configured_hz=analysis['rates']['configured_sensor_hz_from_run_snapshot'],
            rendered_hz=analysis['rates']['rendered_pairs_per_analyzed_source_second'],
            valid_position_frame_hz=analysis['rates']['unique_valid_position_frames_per_analyzed_source_second'],
            physics_rtf=p.get('real_time_factor'), boundary_coverage=p.get('complete_boundary_coverage'),
            control_gates_passed=c.get('passed'), history_sha256=c.get('history_canonical_json_sha256')))
    off = [a for a in analyses if a['render_enabled'] is False and a['completion']['full_requested_duration_completed']]
    result['render_off_comparisons'] = []
    for baseline in off:
        for a in analyses:
            if a['render_enabled'] is not True or not a['completion']['full_requested_duration_completed']:
                continue
            old, new = baseline['physics'].get('real_time_factor'), a['physics'].get('real_time_factor')
            old_hash = baseline['existing_control_gates'].get('history_canonical_json_sha256')
            new_hash = a['existing_control_gates'].get('history_canonical_json_sha256')
            result['render_off_comparisons'].append(dict(off_run=baseline['run'], on_run=a['run'],
                physics_rtf_relative_change=(new/old-1) if old and new else None,
                exact_control_history_json_equal=(old_hash==new_hash) if old_hash and new_hash else None,
                limitation='Exact history equality requires identical scenario/duration/seed. RTF includes original pacing, not unpaced maximum capacity.'))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,nargs='+',required=True)
    parser.add_argument('--comparison-output',type=Path)
    args = parser.parse_args()
    analyses = []
    for run in args.run:
        output = run/'analysis.json'
        if output.exists():
            raise FileExistsError('preserve_derived_analysis_choose_a_new_run_or_explicit_new_output:'+str(output))
        analysis = analyze(run)
        output.write_text(json.dumps(analysis,indent=2,allow_nan=False)+'\n')
        analyses.append(analysis)
        print(json.dumps(dict(output=str(output),configured_hz=analysis['rates']['configured_sensor_hz_from_run_snapshot'],
            rendered_hz=analysis['rates']['rendered_pairs_per_analyzed_source_second'],
            physics_rtf=analysis['physics'].get('real_time_factor'),
            control_gates_passed=analysis['existing_control_gates'].get('passed'))))
    if args.comparison_output:
        if args.comparison_output.exists():
            raise FileExistsError('preserve_comparison_output:'+str(args.comparison_output))
        args.comparison_output.parent.mkdir(parents=True,exist_ok=True)
        args.comparison_output.write_text(json.dumps(compare(analyses),indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
