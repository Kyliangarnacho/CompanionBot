#!/usr/bin/env python3
"""Offline RGB-D visible-surface qualification; never imported by runtime.

Read every archived raw frame. Reconstruct the original mocap skin at the exact
source horizon and verify against *all* archived skin exports before labeling.
The detector/candidate receives RGB/depth/K only; truth is a one-way evaluator.
No physics integration, ROS launch, authority, or navigation request occurs.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.verification.audit_rgbd_roi import sample

LABELS = {0: 'invalid_depth', 1: 'visible_actor_surface',
          2: 'background_no_actor_ray', 3: 'foreground_occluder',
          4: 'depth_behind_actor_or_geometry_mismatch'}


def rows(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    return dict(count=len(a), minimum=float(a.min()), maximum=float(a.max()),
                p50=float(np.percentile(a, 50)), p95=float(np.percentile(a, 95)),
                p99=float(np.percentile(a, 99)), rmse=float(np.sqrt(np.mean(a*a))),
                abs_p95=float(np.percentile(np.abs(a), 95))) if len(a) else dict(count=0)


def actor_scene_time(source_s):
    # Original physics_step changes mocap only at integer step_index %16==0.
    return (int(round(source_s*1000))//16)*.016


def route_pose(configuration, source_s):
    t = actor_scene_time(source_s)
    route = configuration['route']
    times = [w['time_s'] for w in route]
    position = [float(np.interp(t, times, [w['position_ros_m'][i] for w in route])) for i in range(3)]
    yaw = float(np.interp(t, times, np.unwrap([w['yaw_rad'] for w in route])))
    index = max(0, min(len(route)-2, int(np.searchsorted(times, t, side='right')-1)))
    moving = t < times[-1] and np.linalg.norm(np.asarray(route[index+1]['position_ros_m'])-
                                             route[index]['position_ros_m']) > 1e-9
    return t, position, yaw, bool(moving)


def overlaps(a, b):
    x, y, xx, yy = a
    u, v, uu, vv = b
    area = max(0., min(xx, uu)-max(x, u))*max(0., min(yy, vv)-max(y, v))
    return area > .2*min((xx-x)*(yy-y), (uu-u)*(vv-v))


def nearest_skin(meshes, camera, rotation, k, pixels):
    """Closest positive axial-Z skin hit across every person, per exact ray."""
    pixels = np.asarray(pixels, dtype=float).reshape(-1, 2)
    directions = np.column_stack(((pixels[:, 0]-k[0, 2])/k[0, 0],
        (pixels[:, 1]-k[1, 2])/k[1, 1], np.ones(len(pixels))))@rotation.T
    nearest = np.full(len(pixels), np.inf)
    identities = np.full(len(pixels), -1, dtype=np.int16)
    for actor, mesh in enumerate(meshes):
        points, ray_ids, _ = mesh.ray.intersects_location(
            np.tile(camera, (len(pixels), 1)), directions, multiple_hits=True)
        for point, index in zip(points, ray_ids):
            z = float((point-camera)@rotation[:, 2])
            if 0 < z < nearest[index]:
                nearest[index], identities[index] = z, actor
    return nearest, identities


def label_pixels(measured, nearest, identities, tolerance=.01):
    measured, nearest = np.asarray(measured), np.asarray(nearest)
    valid = np.isfinite(measured) & (measured >= .2) & (measured <= 8.)
    hit = np.isfinite(nearest)
    labels = np.zeros(len(measured), dtype=np.uint8)
    labels[valid & ~hit] = 2
    labels[valid & hit & (measured < nearest-tolerance)] = 3
    labels[valid & hit & (measured > nearest+tolerance)] = 4
    labels[valid & hit & (np.abs(measured-nearest) <= tolerance)] = 1
    visible = identities[(labels == 1)]
    actor_counts = Counter(int(x) for x in visible)
    return labels, actor_counts


class ArchivedSkins:
    def __init__(self, run):
        import mujoco
        from companionbot_simulation.core.visual_companion_scene import VisualCompanionActor
        from companionbot_contracts.spatial_geometry import load_spatial_geometry
        self.run, self.root = Path(run), Path(run)/'simulation/rgbd'
        runtime = json.loads((self.root/'rgbd_runtime.json').read_text())
        self.config_path = Path(runtime['configuration'])
        self.config = json.loads(self.config_path.read_text())
        self.model_path = self.run/'simulation/rgbd_model.xml'
        self.model = mujoco.MjModel.from_xml_path(str(self.model_path))
        self.data = mujoco.MjData(self.model)
        self.scene = mujoco.MjvScene(self.model, maxgeom=10000)
        self.c = load_spatial_geometry().mj_to_ros
        self.actors = [VisualCompanionActor(self.model, asset_dir=self.config['character_asset_dir'],
            body_prefix='companion_actor_' if i == 0 else f'rgbd_actor{i}_')
            for i in range(len(self.config['actors']))]
        self.truths = {(r['source_epoch'], r['sequence']): r for r in rows(self.root/'truth_posthoc.jsonl')}
        topology = np.load(self.root/'surface_topology_posthoc.npz')
        self.faces = [topology['faces'][topology['face_actors'] == i]
                      for i in range(len(self.actors))]

    def vertices(self, truth):
        import mujoco
        for actor, config in zip(self.actors, self.config['actors']):
            t, position, yaw, animate = route_pose(config, truth['source_time_s'])
            actor.set_pose(self.data, t, position, yaw, animate=animate)
        mujoco.mj_forward(self.model, self.data)
        mujoco.mjv_updateSkin(self.model, self.data, self.scene)
        return np.asarray(self.scene.skinvert).reshape(-1, 3)@self.c.T

    def validate(self):
        checked = []
        for truth in self.truths.values():
            if not truth.get('surface_file'):
                continue
            path = self.root/truth['surface_file']
            with np.load(path) as original:
                if (int(original['sequence']) != truth['sequence'] or
                        float(original['source_time_s']) != truth['source_time_s']):
                    raise ValueError('archived_skin_source_mismatch')
                delta = float(np.max(np.abs(self.vertices(truth)-original['vertices_ros_m'])))
            checked.append(dict(source_epoch=truth['source_epoch'], sequence=truth['sequence'],
                source_time_s=truth['source_time_s'], max_vertex_absolute_delta_m=delta,
                archived_skin_sha256=sha(path)))
            # Exact equality is intentional: the same installed MuJoCo skinning,
            # mocap asset and recorded source state have no approximate fallback.
            if delta != 0.:
                raise ValueError('reconstructed_skin_not_exact:'+str(truth['sequence']))
        if not checked:
            raise ValueError('no_independent_archived_skin_validation')
        return checked

    def meshes(self, truth):
        vertices = self.vertices(truth)
        return [trimesh.Trimesh(vertices=vertices, faces=f, process=False) for f in self.faces]


def evaluate_frame(sensor, detection, truth, meshes, policies, output, frame_id):
    depth, k = sensor['depth_m'], sensor['K']
    camera, rotation = np.asarray(truth['camera_position_ros_m']), np.asarray(truth['rotation_world_optical'])
    records = []
    for box_index, box in enumerate(detection['boxes']):
        overlap = any(i != box_index and overlaps(box['bbox'], b['bbox'])
                      for i, b in enumerate(detection['boxes']))
        for policy, roi in policies.items():
            result, pixels, _ = sample(depth, box['bbox'], roi)
            nearest, identities = nearest_skin(meshes, camera, rotation, k, pixels)
            measured = depth[pixels[:, 1], pixels[:, 0]]
            labels, actor_counts = label_pixels(measured, nearest, identities)
            label_counts = {LABELS[i]: int(np.count_nonzero(labels == i)) for i in LABELS}
            clean = bool(np.all(labels == 1) and len(actor_counts) == 1)
            valid = bool(result['valid'] and not overlap)
            row = dict(frame_id=frame_id, source_epoch=truth['source_epoch'],
                sequence=truth['sequence'], source_time_s=truth['source_time_s'],
                track_id=box['track_id'], box_index=box_index, bbox=box['bbox'],
                confidence=box['confidence'], policy=policy, depth_gate=result,
                overlapping_detections=overlap, full_geometry_candidate_valid=valid,
                roi_pixel_labels=label_counts, visible_actor_pixel_counts=dict(actor_counts),
                diagnostic_clean_same_actor_surface=clean,
                clean_surface_depth_false_rejection=clean and not result['valid'],
                mixed_or_unobserved_depth_rejection=not clean and not result['valid'],
                output_anchor='visible_torso_surface',
                no_runtime_truth_input=True)
            if 'median_m' in result:
                z, actor = nearest_skin(meshes, camera, rotation, k, [result['pixel']])
                row['anchor_nearest_actor_index'] = int(actor[0])
                row['anchor_ray_skin_z_m'] = float(z[0]) if np.isfinite(z[0]) else None
                if np.isfinite(z[0]):
                    row['anchor_ray_z_error_m'] = result['median_m']-float(z[0])
                    row['anchor_error_within_diagnostic_surface_match'] = abs(row['anchor_ray_z_error_m']) <= .01
                else:
                    row['anchor_ray_misses_all_actor_skins'] = True
            if clean:
                row['surface_residual_range_m'] = stats(measured-np.median(measured))
            row['label_file'] = f'{frame_id}_box{box_index}_{policy}.npz'
            np.savez_compressed(output/row['label_file'], pixels_uv=pixels,
                measured_optical_z_m=measured, nearest_actor_skin_optical_z_m=nearest,
                nearest_actor_index=identities, diagnostic_label=labels,
                source_epoch=truth['source_epoch'], sequence=truth['sequence'],
                source_time_s=truth['source_time_s'])
            records.append(row)
    return records


def summarize_records(records):
    result = {}
    for policy in sorted({r['policy'] for r in records}):
        selected = [r for r in records if r['policy'] == policy]
        accepted = [r for r in selected if r['full_geometry_candidate_valid']]
        clean = [r for r in selected if r['diagnostic_clean_same_actor_surface']]
        result[policy] = dict(candidates=len(selected), depth_valid=sum(r['depth_gate']['valid'] for r in selected),
            overlap_rejections=sum(r['overlapping_detections'] for r in selected),
            valid_after_depth_and_overlap=len(accepted),
            depth_reasons=dict(Counter(r['depth_gate']['reason'] for r in selected)),
            diagnostic_clean_surface_candidates=len(clean),
            diagnostic_clean_surface_false_rejections=sum(r['clean_surface_depth_false_rejection'] for r in selected),
            diagnostic_clean_surface_false_rejection_rate=sum(r['clean_surface_depth_false_rejection'] for r in selected)/len(clean) if clean else None,
            accepted_anchor_ray_misses=sum(r.get('anchor_ray_misses_all_actor_skins', False) for r in accepted),
            accepted_anchor_ray_z_error_m=stats([r['anchor_ray_z_error_m'] for r in accepted if 'anchor_ray_z_error_m' in r]),
            accepted_with_background_pixels=sum(r['roi_pixel_labels']['background_no_actor_ray'] > 0 for r in accepted),
            accepted_with_foreground_pixels=sum(r['roi_pixel_labels']['foreground_occluder'] > 0 for r in accepted),
            accepted_with_multiple_actor_surfaces=sum(len(r['visible_actor_pixel_counts']) > 1 for r in accepted),
            accepted_anchor_beyond_inherited_abs_p95_limit_count=sum(abs(r.get('anchor_ray_z_error_m', 0.)) > .09 for r in accepted),
            rejected_clean_surface_examples=[dict(frame_id=r['frame_id'], track_id=r['track_id'],
                support=r['depth_gate'].get('support_fraction'), median_m=r['depth_gate'].get('median_m'))
                for r in selected if r['clean_surface_depth_false_rejection']][:8])
    return result


def archives(config, output):
    all_records, manifests = [], []
    for split, run_path in config['archive_runs'].items():
        run = ROOT/run_path
        source = ArchivedSkins(run)
        verified = source.validate()
        detections = {(r['source_epoch'], r['sequence']): r for r in rows(run/'detections.jsonl')}
        epochs = {key[0] for key in source.truths}
        if len(epochs) != 1:
            raise ValueError('ambiguous_archive_source_epoch')
        epoch = next(iter(epochs))
        frame_manifest, missing = [], Counter()
        split_records = []
        for path in sorted(source.root.glob('sensor_frame_*.npz')):
            with np.load(path) as sensor:
                seq, source_time = int(sensor['sequence']), float(sensor['source_time_s'])
                key = (epoch, seq)
                if key not in source.truths or key not in detections:
                    missing['exact_source_detection_or_truth_missing'] += 1
                    continue
                truth, detection = source.truths[key], detections[key]
                if abs(source_time-truth['source_time_s']) > 1e-12 or abs(source_time-detection['source_time_s']) > 1e-12:
                    raise ValueError('source_frame_time_mismatch')
                frame_id = split+'_'+str(seq).zfill(6)
                frame_records = evaluate_frame(sensor, detection, truth, source.meshes(truth),
                    config['candidates'], output, frame_id)
                for row in frame_records:
                    row['split'] = split
                    row['source_raw_file'] = str(path.relative_to(ROOT))
                split_records.extend(frame_records)
                poses = [route_pose(c, source_time) for c in source.config['actors']]
                frame_manifest.append(dict(frame_id=frame_id, source_epoch=epoch, sequence=seq,
                    source_time_s=source_time, raw_path=str(path.relative_to(ROOT)), raw_sha256=sha(path),
                    camera_optical_position_ros_m=truth['camera_position_ros_m'],
                    actor_positions_ros_m=[p[1] for p in poses], actor_yaws_rad=[p[2] for p in poses],
                    actor_animation_times_s=[p[0] if p[3] else 0. for p in poses],
                    detected_boxes=len(detection['boxes']),
                    rgbd_exact_same_source=True, evaluation_skin_reconstructed_exact=True))
        all_records.extend(split_records)
        manifests.append(dict(split=split, run=run_path, model_sha256=sha(source.model_path),
            actor_configuration_sha256=sha(source.config_path), validated_archived_skin_frames=verified,
            all_saved_raw_frames=len(list(source.root.glob('sensor_frame_*.npz'))),
            evaluated_frames=len(frame_manifest), exclusions=dict(missing),
            frames=frame_manifest, policies=summarize_records(split_records),
            independent_heldout_scene=False))
        print(json.dumps(dict(split=split, frames=len(frame_manifest), records=len(split_records))), flush=True)
    return all_records, manifests


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    config = json.loads(args.config.read_text())
    started, cpu = time.perf_counter(), time.process_time()
    records, manifests = archives(config, args.output_dir)
    summary = dict(schema_version=1, purpose=__doc__, config_sha256=sha(args.config),
        sampling=config['archive_sampling'], manifests=manifests, policies=summarize_records(records),
        wall_s=time.perf_counter()-started, process_cpu_s=time.process_time()-cpu,
        runtime_geometry_changed=False, social_motion_authorized=False,
        gate_b='PARTIAL: all archived raw pixels qualified; independent orientation/distance/occlusion fixtures pending',
        gate_c='NOT_PROMOTED: independent heldout and full runtime gates required',
        limitations=[
            'Archived repeated runs use the same original route and yaw; they are not independent held-out scenes.',
            'Pixel labels describe the full original stride-2 ROI sample, not every camera pixel.',
            'All-pixel clean rejection is a sufficient false-rejection witness; mixed pixels alone do not prove that safe surface measurement is impossible.',
            'Other-person ray hits are explicit; intended real-person identity is not inferred from actor origins.',
            'Diagnostic 1cm skin/raster agreement is not D435 accuracy or a new motion threshold.',
            'ROI candidate evaluation does not bypass full source/TF/epoch/TTL/confidence validity.',
            'No live costmap cycle visibility, future gap, calibrated covariance or planner-read certificate is produced.'])
    (args.output_dir/'rows.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    (args.output_dir/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(dict(records=len(records), policies=summary['policies'], wall_s=summary['wall_s']), indent=2))


if __name__ == '__main__':
    main()
