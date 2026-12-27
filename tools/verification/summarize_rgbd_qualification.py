#!/usr/bin/env python3
"""Assemble bounded offline surface evidence and disclose qualification gaps."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.verification.qualify_rgbd_surfaces import rows, sha, summarize_records


def sampled_visibility(config, archive_rows):
    result = {}
    for split, run_path in config['archive_runs'].items():
        observations = rows(ROOT/run_path/'persons.jsonl')
        by_key = defaultdict(list)
        for observation in observations:
            by_key[(observation['source_epoch'], observation['sequence'])].append(observation)
        frame = defaultdict(list)
        for row in archive_rows:
            if row['split'] == split and row['policy'] == 'production':
                frame[(row['source_epoch'], row['sequence'])].append(row)
        per_actor = defaultdict(lambda:dict(visible_raw_snapshot_witnesses=0,
            fresh_actual_consumer_snapshot_witnesses=0, rows=[]))
        for key, boxes in sorted(frame.items()):
            visible = {int(actor) for box in boxes for actor in box['visible_actor_pixel_counts']}
            good_ids = {p['track_id'] for obs in by_key[key] if obs.get('consumer_valid')
                        for p in obs['observations'] if p.get('position_valid')}
            measured = {box['anchor_nearest_actor_index'] for box in boxes
                        if box['track_id'] in good_ids and
                        box.get('anchor_nearest_actor_index', -1) >= 0}
            for actor in visible:
                counter = per_actor[actor]
                counter['visible_raw_snapshot_witnesses'] += 1
                counter['fresh_actual_consumer_snapshot_witnesses'] += actor in measured
                counter['rows'].append(dict(source_epoch=key[0], sequence=key[1],
                    source_time_s=boxes[0]['source_time_s'],
                    fresh_actual_consumer_position=actor in measured))
        for counter in per_actor.values():
            counter['sampled_witness_fraction'] = (counter['fresh_actual_consumer_snapshot_witnesses']/
                                                   counter['visible_raw_snapshot_witnesses'])
        result[split] = dict(actors=dict(per_actor),
            semantics='Positive visibility witnesses from actual same-source depth agreeing with a posed actor ray at stride-2 sampled ROI pixels; cannot infer invisibility from no witness. Consumer counters report runtime-accepted output whose anchor ray intersects that actor; this is neither verified track identity nor proof of anchor accuracy. Sampled raw-frame coverage, never all Costmap-cycle coverage.',
            absence_of_new_position_is_measured=True, live_costmap_visibility_denominator_qualified=False)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--dataset-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path,
        help='Independent derived summary path; refuses to overwrite existing evidence')
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    archive_root, independent_root = args.dataset_dir/'archive', args.dataset_dir/'independent'
    archive = json.loads((archive_root/'summary.json').read_text())
    independent = json.loads((independent_root/'summary.json').read_text())
    archive_rows, independent_rows = rows(archive_root/'rows.jsonl'), rows(independent_root/'rows.jsonl')
    inherited = config['inherited_qualification']
    candidate_checks = {}
    for split in ('development', 'heldout'):
        metric = independent['split_summaries'][split]['previous_narrow']['accepted_anchor_ray_z_error_m']
        candidate_checks[split] = dict(
            accepted_anchor_count=metric['count'],
            ray_z_rmse_pass=metric['rmse'] <= inherited['ray_z_rmse_max_m'],
            ray_z_abs_p95_pass=metric['abs_p95'] <= inherited['ray_z_abs_p95_max_m'],
            scope='Only optical-Z discrepancy to closest posed skin along output anchor ray; not complete human 3D/body geometry or calibrated D435 covariance')
    all_rows = archive_rows+independent_rows
    examples = {}
    for kind, predicate in (
        ('clean_visible_surface_false_rejections', lambda r:r['clean_surface_depth_false_rejection']),
        ('rejected_background_mixture', lambda r:not r['depth_gate']['valid'] and r['roi_pixel_labels']['background_no_actor_ray'] > 0),
        ('rejected_foreground_occluder', lambda r:not r['depth_gate']['valid'] and r['roi_pixel_labels']['foreground_occluder'] > 0),
        ('accepted_multi_person_roi', lambda r:r['full_geometry_candidate_valid'] and len(r['visible_actor_pixel_counts']) > 1),
        ('accepted_with_background_pixels', lambda r:r['full_geometry_candidate_valid'] and r['roi_pixel_labels']['background_no_actor_ray'] > 0),
        ('rejected_anchor_misses_all_people', lambda r:not r['depth_gate']['valid'] and r.get('anchor_ray_misses_all_actor_skins', False))):
        selected = [r for r in all_rows if predicate(r)]
        examples[kind] = dict(count=len(selected), examples=selected[:5])
    artifacts = [args.config, Path(__file__), ROOT/'tools/verification/qualify_rgbd_surfaces.py',
        ROOT/'tools/verification/generate_rgbd_qualification.py',
        ROOT/'tools/verification/qualify_rgbd_timeliness.py',
        archive_root/'summary.json', archive_root/'rows.jsonl',
        independent_root/'summary.json', independent_root/'rows.jsonl', independent_root/'detections.jsonl']
    summary = dict(schema_version=1, config_sha256=sha(args.config),
        frames=dict(archive=sum(m['all_saved_raw_frames'] for m in archive['manifests']),
            archive_saved=sum(m['all_saved_raw_frames'] for m in archive['manifests']),
            archive_evaluated=sum(m['evaluated_frames'] for m in archive['manifests']),
            archive_excluded=sum(m['all_saved_raw_frames']-m['evaluated_frames'] for m in archive['manifests']),
            archive_exclusions_by_run={m['split']:m['exclusions'] for m in archive['manifests']},
            independent=independent['frame_count']),
        all_policy_roi_evaluations=len(all_rows),
        exact_reconstruction=dict(archived_skin_frames=sum(len(m['validated_archived_skin_frames']) for m in archive['manifests']),
            maximum_vertex_delta_m=max(v['max_vertex_absolute_delta_m'] for m in archive['manifests'] for v in m['validated_archived_skin_frames'])),
        archive_policies=summarize_records(archive_rows), independent_split_policies=independent['split_summaries'],
        candidate_inherited_ray_error_checks=candidate_checks,
        examples=examples, sampled_actual_visibility=sampled_visibility(config, archive_rows),
        gate_b='BOUNDED_DATASET_ESTABLISHED; interruption/identity and live-cycle visibility coverage not fully certified',
        gate_c='OFFLINE_CANDIDATE_IMPROVES; NOT_PROMOTED; production geometry unchanged',
        decision='STOP_AFTER_ONE_PRE_REGISTERED_CANDIDATE; NO_SOCIAL_MOTION',
        interpretation=[
            'Every original stride-2 ROI sample receives a category; some samples hit multiple persons in a single detection ROI.',
            'Every algorithm-sampled stride-2 ROI pixel is classified; unsampled pixels are not qualified by this dataset.',
            'All sampled pixels agreeing with one visible person establish a sufficient pure-surface rejection witness under the declared diagnostic tolerance. This does not by itself prove that the output median anchor satisfies every inherited error gate.',
            'A mixed ROI does not by itself prove that safe geometry is impossible; raw pixel proportions and anchor errors remain separate evidence.',
            'No clean witness does not mean no false rejection: strict all-pixel clean definition is deliberately a sufficient-only witness.',
            'Absence of detected overlap is not evidence of no physical occlusion: YOLO can merge an occluded pair into one box.',
            'Closest actor along an output ray is a post-hoc surface label, never verified track identity or a runtime association input.',
            'Rejected anchor rays missing every actor skin are evidence against accepting that specific median anchor; they do not prove that every possible surface method must fail on the whole frame.',
            'Candidate improves frozen independent ray metrics but its association continuity, calibrated uncertainty and actual live consumer coverage remain unqualified.',
            'No actual positions/Hz are manufactured for the offline candidate; it has not run through live TF/TTL/Costmap.'],
        uncovered=[
            'True cross-time person identity, ByteTrack ID swaps during long occlusion, and epoch reset with moving people',
            'Independent different avatars/clothing/materials and full shelf occlusion population',
            'Calibrated D435 invalid-depth/registration/material statistics; only saved/rendered NaN pixels are observed',
            'Every visible person at every live local/global Costmap update and actual source-specific planner grid read',
            'CPU/RSS of a candidate in the complete formal load, and all D435-supported modes on Pi5'],
        runtime_geometry_changed=False, social_motion_authorized=False,
        input_artifact_sha256={str(p.resolve().relative_to(ROOT)):sha(p) for p in artifacts})
    output = args.output or args.dataset_dir/'qualification_summary.json'
    if args.output and output.exists():
        raise SystemExit('Refuse overwriting evidence: '+str(output))
    output.write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(dict(gate_b=summary['gate_b'], gate_c=summary['gate_c'], frames=summary['frames'],
        ray_checks=candidate_checks, sampled_actual_visibility=summary['sampled_actual_visibility']), indent=2))


if __name__ == '__main__':
    main()
