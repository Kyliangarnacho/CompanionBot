#!/usr/bin/env python3
"""Three fixed RGB-D policies, post-hoc only; no runtime import or truth input.

C borrows OpenCV's native floating-range floodFill, adapting its mask to the
unchanged stride-2 torso grid. Fixed seeds must share one local depth component.
The result is an actual sampled surface anchor. Independent labels are read
only after every candidate output has been computed.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import resource
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.verification.audit_rgbd_roi import sample


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def component_candidate(depth, box, configuration):
    """Sensor-only C; returns actual sample indices, never GT-selected pixels."""
    _, pixels, valid = sample(depth, box, configuration['roi'])
    xs, ys = np.unique(pixels[:, 0]), np.unique(pixels[:, 1])
    shape = (len(ys), len(xs))
    z = np.ascontiguousarray(depth[pixels[:, 1], pixels[:, 0]].reshape(shape), dtype=np.float32)
    valid = valid.reshape(shape)
    result = dict(valid=False, reason='insufficient_valid_depth', sample_count=int(valid.sum()),
                  valid_fraction=float(valid.mean()), pixel=None)
    if valid.sum() < configuration['minimum_samples'] or valid.mean() < configuration['minimum_valid_fraction']:
        return result, pixels, np.zeros(len(pixels), dtype=bool)
    seeds = [(min(shape[1]-1, int(round(x*(shape[1]-1)))),
              min(shape[0]-1, int(round(y*(shape[0]-1)))))
             for x, y in configuration['seed_normalized_in_roi']]
    if any(not valid[y, x] for x, y in seeds):
        result['reason'] = 'invalid_depth_seed'
        return result, pixels, np.zeros(len(pixels), dtype=bool)
    mask = np.ones((shape[0]+2, shape[1]+2), dtype=np.uint8)
    mask[1:-1, 1:-1] = (~valid).astype(np.uint8)
    safe_z = z.copy()
    safe_z[~valid] = 0.
    tolerance = configuration['neighbour_axial_depth_max_delta_m']
    cv2.floodFill(safe_z, mask, seeds[0], 0., tolerance, tolerance,
                  configuration['connectivity'] | cv2.FLOODFILL_MASK_ONLY | (2 << 8))
    selected = mask[1:-1, 1:-1] == 2
    result['component_count'] = int(selected.sum())
    result['component_fraction_of_valid'] = float(selected.sum()/valid.sum())
    if not all(selected[y, x] for x, y in seeds):
        result['reason'] = 'inconsistent_depth_seeds'
    elif selected.sum() < configuration['minimum_samples'] or result['component_fraction_of_valid'] < configuration['minimum_component_fraction_of_valid']:
        result['reason'] = 'insufficient_connected_surface'
    else:
        actual_pixels = pixels[selected.ravel()]
        distances = np.sum((actual_pixels-actual_pixels.mean(axis=0))**2, axis=1)
        anchor = actual_pixels[int(np.argmin(distances))]
        actual_z = float(depth[anchor[1], anchor[0]])
        result.update(valid=True, reason='ok', pixel=anchor.tolist(), median_m=actual_z,
                      anchor_depth_is_actual_sample=True,
                      component_z_range_m=[float(z[selected].min()), float(z[selected].max())],
                      component_z_std_m=float(z[selected].std()),
                      covariance_calibrated=False)
    return result, pixels, selected.ravel()


def statistics(values):
    a = np.asarray(values, dtype=float)
    return dict(count=len(a), rmse=float(np.sqrt(np.mean(a*a))),
                abs_p95=float(np.percentile(np.abs(a), 95)), maximum=float(np.max(np.abs(a)))) if len(a) else dict(count=0)


def evaluate(config, output):
    started = time.perf_counter()
    results, inputs = [], {}
    for dataset in ('archive', 'independent'):
        directory = ROOT/config['datasets'][dataset]
        rows_path = directory/'rows.jsonl'
        inputs[str(rows_path.relative_to(ROOT))] = sha(rows_path)
        old_rows = [json.loads(x) for x in rows_path.read_text().splitlines()]
        # Original production and narrow policies retain their independently
        # saved outputs; there is no reinterpretation of a failed old run.
        for old in old_rows:
            policy = {'production': 'A', 'previous_narrow': 'B'}[old['policy']]
            row = dict(dataset=dataset, split=old['split'], frame_id=old['frame_id'],
                       track_id=old['track_id'], policy=policy, valid=old['full_geometry_candidate_valid'],
                       reason='overlapping_detections' if old['overlapping_detections'] else old['depth_gate']['reason'],
                       source_epoch=old['source_epoch'], sequence=old['sequence'],
                       source_time_s=old['source_time_s'], covariance_calibrated=False,
                       independent_intended_identity_known=False,
                       support_clean_single_actor=old['diagnostic_clean_same_actor_surface'],
                       support_actor_counts=old['visible_actor_pixel_counts'],
                       anchor_ray_z_error_m=old.get('anchor_ray_z_error_m'),
                       anchor_ray_misses_all_actor_skins=old.get('anchor_ray_misses_all_actor_skins', False),
                       anchor_agrees_visible_skin=old.get('anchor_error_within_diagnostic_surface_match', False),
                       full_online_contract_evaluated=False)
            results.append(row)
        for old in (r for r in old_rows if r['policy'] == 'production'):
            raw_path = ROOT/old['source_raw_file'] if dataset == 'archive' else directory/old['source_raw_file']
            with np.load(raw_path) as sensor:
                depth, k = sensor['depth_m'], sensor['K']
                if int(sensor['sequence']) != old['sequence'] or float(sensor['source_time_s']) != old['source_time_s']:
                    raise ValueError('raw_source_mismatch')
                begin = time.perf_counter()
                result, pixels, selected = component_candidate(depth, old['bbox'], config['candidate_C'])
                elapsed = time.perf_counter()-begin
            # Truth access begins here. No truth is passed to C above.
            label_path = directory/old['label_file']
            with np.load(label_path) as labels:
                if not np.array_equal(labels['pixels_uv'], pixels):
                    raise ValueError('candidate_and_independent_pixel_grid_mismatch')
                if str(labels['source_epoch']) != old['source_epoch'] or int(labels['sequence']) != old['sequence']:
                    raise ValueError('label_source_mismatch')
                diagnostic = labels['diagnostic_label']
                actors = labels['nearest_actor_index']
                visible = selected & (diagnostic == 1)
                actor_counts = Counter(int(x) for x in actors[visible])
                dominant = actor_counts.most_common(1)[0][1] if actor_counts else 0
                purity = dominant/int(selected.sum()) if selected.any() else 0.
                anchor_agrees, error, error3d, anchor_actor = False, None, None, None
                if result.get('pixel') is not None:
                    index = int(np.flatnonzero(np.all(pixels == result['pixel'], axis=1))[0])
                    nearest = float(labels['nearest_actor_skin_optical_z_m'][index])
                    anchor_actor = int(actors[index])
                    anchor_agrees = bool(diagnostic[index] == 1)
                    if np.isfinite(nearest):
                        error = result['median_m']-nearest
                        u, v = result['pixel']
                        error3d = abs(error)*float(np.linalg.norm([(u-k[0,2])/k[0,0], (v-k[1,2])/k[1,1], 1.]))
                row = dict(dataset=dataset, split=old['split'], frame_id=old['frame_id'],
                    source_epoch=old['source_epoch'], sequence=old['sequence'], source_time_s=old['source_time_s'],
                    track_id=old['track_id'], policy='C', valid=result['valid'] and not old['overlapping_detections'],
                    reason='overlapping_detections' if old['overlapping_detections'] else result['reason'],
                    candidate=result, selected_surface_pixel_count=int(selected.sum()),
                    selected_visible_dominant_actor_fraction=purity,
                    support_clean_single_actor=bool(selected.any() and np.all(diagnostic[selected] == 1) and len(actor_counts) == 1),
                    support_actor_counts=dict(actor_counts), anchor_actor_index=anchor_actor,
                    anchor_agrees_visible_skin=anchor_agrees,
                    anchor_ray_misses_all_actor_skins=anchor_actor == -1 if anchor_actor is not None else False,
                    anchor_ray_z_error_m=error, anchor_ray_3d_error_m=error3d,
                    computation_wall_s=elapsed, no_runtime_truth_input=True,
                    independent_intended_identity_known=False, full_online_contract_evaluated=False,
                    covariance_calibrated=False)
            results.append(row)
    summary = dict(schema_version=1, purpose=__doc__, inputs=inputs, opencv_version=cv2.__version__,
                   runtime_geometry_changed=False, selected_production_policy='A',
                   social_motion_authorized=False, summaries={})
    for dataset, split in sorted({(r['dataset'], r['split']) for r in results}):
        key = dataset+'/'+split
        summary['summaries'][key] = {}
        for policy in ('A', 'B', 'C'):
            group = [r for r in results if (r['dataset'], r['split'], r['policy']) == (dataset, split, policy)]
            accepted = [r for r in group if r['valid']]
            summary['summaries'][key][policy] = dict(candidates=len(group), accepted=len(accepted),
                reasons=dict(Counter(r['reason'] for r in group)),
                accepted_anchor_not_visible_skin=sum(not r['anchor_agrees_visible_skin'] for r in accepted),
                accepted_anchor_misses_all_people=sum(r['anchor_ray_misses_all_actor_skins'] for r in accepted),
                accepted_multiple_people_in_support=sum(len(r['support_actor_counts']) > 1 for r in accepted),
                accepted_support_not_clean_single_actor=sum(not r['support_clean_single_actor'] for r in accepted),
                clean_supported_rejections=sum(r['support_clean_single_actor'] and not r['valid'] for r in group),
                optical_z_error_m=statistics([r['anchor_ray_z_error_m'] for r in accepted if r['anchor_ray_z_error_m'] is not None]),
                actual_sample_3d_error_m=statistics([r['anchor_ray_3d_error_m'] for r in accepted if r.get('anchor_ray_3d_error_m') is not None]),
                computation_wall_s=statistics([r['computation_wall_s'] for r in group if 'computation_wall_s' in r]))
    qualified = all(r['anchor_agrees_visible_skin'] and r['selected_visible_dominant_actor_fraction'] >= config['qualification']['accepted_sample_dominant_actor_fraction_min']
                    and len(r['support_actor_counts']) == 1 for r in results if r['dataset'] == 'independent' and r['policy'] == 'C' and r['valid'])
    summary.update(independent_candidate_surface_gate_passed=qualified,
        candidate_promoted=False,
        decision='RETAIN_A: C independent geometry failed' if not qualified else 'RETAIN_A: online identity/TF/TTL/coverage and negative qualification remain required',
        finite_candidate_search_stopped=True, wall_s=time.perf_counter()-started,
        peak_process_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*1024,
        limitations=['Existing finite fixture poses were not collision-certified dynamic scenes.',
                    'Previously inspected held-out fixtures are a regression set; new encounter split is the new held-out evidence.',
                    'Actor pixel ownership cannot certify a detector-intended permanent identity.',
                    'A/B anchors are median depths at an unsampled projected ray; C anchor is an actual selected sample.',
                    'C computation is Python/OpenCV research cost, not production C++ runtime or Pi5 certification.',
                    'No covariance is a calibrated probability bound; no human center or occupancy is inferred.',
                    'Offline elapsed times exclude real acquisition, detector, TF and consumers.'])
    (output/'rows.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in results))
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    evaluate(json.loads(args.config.read_text()), args.output_dir)
