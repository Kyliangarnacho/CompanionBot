#!/usr/bin/env python3
"""Saved end-to-end RGB-D timeliness facts, with conservative missing evidence.

No extrapolation, TTL extension, new clock, or simulated consumer is introduced.
Track IDs remain scoped to their original source epoch; Costmap status does not
carry identity or planner-read time, so those qualifications remain unavailable.
"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.verification.analyze_social_reliability import analyze
from tools.verification.qualify_rgbd_surfaces import rows, sha, stats

TTL = .2


def load(path, default=None):
    return json.loads(Path(path).read_text()) if Path(path).is_file() else default


def valid_positions(row):
    return [p for p in row.get('observations', []) if p.get('position_valid')]


def consumer_facts(persons, duration):
    samples = {}
    for row in persons:
        if row.get('consumer_valid') and valid_positions(row):
            samples.setdefault((row['source_epoch'], row['sequence']), row)
    grouped = defaultdict(list)
    for row in samples.values():
        for person in valid_positions(row):
            grouped[(row['source_epoch'], person['track_id'])].append((row, person))
    per_id = []
    for (epoch, track_id), entries in sorted(grouped.items()):
        entries.sort(key=lambda item:item[0]['source_time_s'])
        source = [r['source_time_s'] for r, _ in entries]
        host = [r['arrival_host_s'] for r, _ in entries]
        source_gaps, host_gaps = np.diff(source), np.diff(host)
        covariances = [np.linalg.eigvalsh(np.asarray(p['position_covariance']).reshape(3, 3))
                       for _, p in entries if 'position_covariance' in p]
        per_id.append(dict(source_epoch=epoch, track_id=track_id,
            valid_position_samples=len(entries), samples_per_full_run_second=len(entries)/duration,
            first_source_s=source[0], last_source_s=source[-1],
            source_inter_sample_gap_s=stats(source_gaps), host_inter_arrival_gap_s=stats(host_gaps),
            remaining_host_ttl_at_consumer_s=stats([TTL-r['consumer_host_age_s'] for r, _ in entries]),
            remaining_source_ttl_at_consumer_s=stats([TTL-r['consumer_source_age_s'] for r, _ in entries]),
            velocity_valid_samples=sum(p.get('velocity_valid', False) for _, p in entries),
            covariance_eigenvalues_m2=stats(np.concatenate(covariances)) if covariances else dict(count=0),
            covariance_semantics='engineering floors only; no calibrated confidence coverage',
            physical_actor_identity='unavailable in typed runtime observations; do not merge IDs across epochs'))
    epochs = {r['source_epoch'] for r in samples.values()}
    # Source seconds cannot be merged/subtracted across epochs. These finite
    # recordings each have one epoch; retain unavailable for a mixed-epoch file.
    any_source = sorted({r['source_time_s'] for r in samples.values()}) if len(epochs) <= 1 else []
    no_position = []
    if any_source:
        no_position.append(dict(begin_source_s=0., end_source_s=any_source[0],
            duration_s=any_source[0], censored='left_startup'))
        no_position.extend(dict(begin_source_s=a, end_source_s=b, duration_s=b-a, censored=None)
                           for a,b in zip(any_source,any_source[1:]))
        no_position.append(dict(begin_source_s=any_source[-1], end_source_s=duration,
            duration_s=duration-any_source[-1], censored='right_end_of_observation'))
    elif not samples:
        no_position.append(dict(begin_source_s=0., end_source_s=duration,
            duration_s=duration, censored='both_startup_and_end'))
    return dict(valid_position_frames=len(samples), valid_position_frame_hz=len(samples)/duration,
        per_epoch_track=per_id,
        any_person_source_inter_valid_gap_s=stats(np.diff(any_source)),
        any_person_no_valid_position_intervals_including_censored_boundaries=no_position,
        longest_observed_no_valid_position_interval_s=max((i['duration_s'] for i in no_position), default=None),
        interruption_semantics='Intervals without a new accepted valid-position sample; not durations of expired TTL. Latest invalid/empty snapshots can clear positions before the previous TTL, so inter-sample gaps cannot be converted to actual freshness coverage.',
        interruption_epoch_scope='single source epoch' if len(epochs) <= 1 else 'unavailable: multiple source epochs have no common source-time interval',
        interruption_visibility='No-valid-position intervals do not alone establish physical visibility; match exact raw-snapshot pixel witnesses separately.',
        consumer_host_age_valid_frames_s=stats([r['consumer_host_age_s'] for r in samples.values()]),
        remaining_host_ttl_valid_frames_s=stats([TTL-r['consumer_host_age_s'] for r in samples.values()]))


def costmap_facts(run, persons):
    by_sequence = defaultdict(list)
    for row in persons:
        if row.get('consumer_valid') and valid_positions(row):
            by_sequence[row['sequence']].append(row)
    result = {}
    for layer in ('local', 'global'):
        path = run/(layer+'_status.jsonl')
        statuses = rows(path) if path.is_file() else []
        fresh = [r for r in statuses if r.get('reason') == 'fresh_surface']
        witnesses = []
        unlinked = Counter()
        for status in fresh:
            seq = int(status['sequence'])
            candidates = by_sequence.get(seq, [])
            epochs = {r['source_epoch'] for r in candidates}
            if len(epochs) != 1:
                unlinked['no_unique_epoch_for_status_sequence'] += 1
                continue
            unique = {(r['source_epoch'], r['sequence']): r for r in candidates}
            if len(unique) != 1:
                unlinked['ambiguous_person_snapshot'] += 1
                continue
            person = next(iter(unique.values()))
            age = float(status['host_age_s'])
            witnesses.append(dict(source_epoch=person['source_epoch'], sequence=seq,
                source_time_s=person['source_time_s'],
                status_recorder_arrival_host_s=status['arrival_host_s'],
                layer_update_reported_host_age_s=age,
                layer_update_remaining_host_ttl_s=TTL-age,
                update_host_s_inferred_from_reported_age=person['acquisition_host_s']+age,
                complete_snapshot_position_valid_track_ids=[p['track_id'] for p in valid_positions(person)],
                actual_layer_surface_count=int(status['surface_count']),
                timestamp_semantics='Status age sampled after updateCosts work; inferred host time is the status-age sampling boundary, not an atomic cell-write or planner-read timestamp. Status age is rounded to six decimal places.',
                identity_at_layer='not explicitly reported by status; snapshot IDs are contextual only',
                mode=status['mode'], actual_master_merge=status['mode'] == 'SOCIAL'))
        result[layer] = dict(actual_update_cycles=len(statuses), actual_fresh_surface_cycles=len(fresh),
            fresh_cycle_fraction_all_cycles=len(fresh)/len(statuses) if statuses else None,
            source_sequences=[w['sequence'] for w in witnesses],
            layer_reported_host_age_fresh_s=stats([float(r['host_age_s']) for r in fresh]),
            remaining_ttl_at_actual_fresh_update_s=stats([TTL-float(r['host_age_s']) for r in fresh]),
            actual_witnesses=witnesses, unlinked=dict(unlinked),
            individually_visible_person_cycle_coverage=None,
            planner_read_age_s=None,
            planner_read_evidence='not recorded by layer status; GetCostmap or update events are not planner grid reads')
    return result


def qualify_run(run):
    run = Path(run)
    summary, _ = analyze(run)
    persons = rows(run/'persons.jsonl')
    return dict(run=str(run.relative_to(ROOT)),
        source_duration_s=summary['source_duration_s'],
        frame_accounting=summary['frame_accounting'],
        stages_s=summary['stage_latencies_s'],
        consumer=consumer_facts(persons, summary['source_duration_s']),
        costmaps=costmap_facts(run, persons),
        tf=summary['event_coverage']['geometry_counts'],
        optimistic_ttl_windows=summary['measured_ttl_coverage'],
        resources=summary.get('resource_analysis', summary.get('resources')),
        input_sha256=summary['input_sha256'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    config = load(args.config)
    runs = [qualify_run(ROOT/path) for path in config['archive_runs'].values()]
    summary = dict(schema_version=1, config_sha256=sha(args.config), runs=runs,
        ttl_s=TTL, changed_ttl=False, motion_authorized=False,
        ideal_sampling_illustration=dict(frame_rate_hz=8., period_s=.125,
            constant_delay_s=.130, remaining_ttl_s=.070,
            ideal_coverage_fraction_if_every_frame_valid=.070/.125,
            maximum_constant_delay_for_95pct_ideal_coverage_s=TTL-.95*.125,
            semantics='Illustration only, not empirical percentile or future coverage bound'),
        structural_findings=[
            'The 200ms deadline begins at acquisition; valid arrival P95 alone cannot qualify coverage.',
            'Fresh arrays replace the complete prior snapshot; invalid or absent people do not retain old points.',
            'At 8Hz and constant 130ms delay even every-frame success leaves only 56% ideal continuous-time freshness.',
            'Global Costmap 2Hz caches master costs/current between updates; update freshness does not certify planner read age.',
            'Current saved real planner run had no fresh global surface and no triggered goals; no fresh planner-read witness exists.',
            'The observed profile is not all D435-supported modes or Pi5 configurations; hardware-route impossibility is not established.'],
        gate_d='NOT_QUALIFIED',
        unavailable=[
            'Visibility-qualified denominator for each physical person at every actual Costmap cycle',
            'Planner lock/read timestamps bound to source-specific social cells',
            'Future longest gap, calibrated person uncertainty, occlusion/ID identity continuity',
            'D435 capture/synchronization and Pi5/STM32 measured physical bounds'],
        finite_stop='Do not search more geometry or frame-rate modes to repair an unqualified planner cache/authority contract; retain NO-GO and unchanged production policy.')
    (args.output_dir/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(dict(gate_d=summary['gate_d'],
        runs=[dict(run=r['run'], consumer=r['consumer'],
            costmaps={k:{a:b for a,b in v.items() if a != 'actual_witnesses'}
                      for k,v in r['costmaps'].items()}) for r in runs]), indent=2))


if __name__ == '__main__':
    main()
