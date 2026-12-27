#!/usr/bin/env python3
"""Offline ONLY: compare typed observations against separately exported geometry.

This tool is never imported by simulation, perception or motion. Actor assignment
is per-frame evaluation pairing, never identity truth for ByteTrack or ReID.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation
import trimesh


def rows(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]


def stats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    return dict(count=len(a), mean=float(a.mean()), rmse=float(np.sqrt(np.mean(a*a))),
                p50=float(np.percentile(a, 50)), p95=float(np.percentile(a, 95)),
                p99=float(np.percentile(a, 99)), abs_p95=float(np.percentile(np.abs(a), 95)),
                minimum=float(a.min()), maximum=float(a.max())) if len(a) else dict(count=0)


def to_world(point, frame, truth):
    point = np.asarray(point, dtype=float)
    if frame == 'base_footprint':
        yaw = Rotation.from_matrix(truth['rotation_world_body']).as_euler('xyz')[2]
        origin = np.asarray(truth['chassis_position_ros_m'])*[1., 1., 0.]
        return Rotation.from_euler('z', yaw).apply(point)+origin
    if frame == 'base_link':
        return np.asarray(truth['rotation_world_body'])@point+truth['chassis_position_ros_m']
    if frame == 'camera_optical_frame':
        return np.asarray(truth['rotation_world_optical'])@point+truth['camera_position_ros_m']
    raise ValueError('unsupported_evaluation_frame:'+frame)


def evaluate(run, output):
    run, output = Path(run), Path(output)
    truth_root = run/'simulation/rgbd'
    if not truth_root.is_dir():
        truth_root = run/'rgbd'
    truth_rows = rows(truth_root/'truth_posthoc.jsonl')
    truths = {(r.get('source_epoch', ''), r['sequence']): r for r in truth_rows}
    observations = rows(run/'persons.jsonl')
    topology_path = truth_root/'surface_topology_posthoc.npz'
    topology = np.load(topology_path) if topology_path.is_file() else None
    records, failures = [], Counter()
    both_valid_sequences = set()
    visible_tracks, nearest_actors = set(), set()
    for observation in observations:
        if not observation['available']:
            failures['unavailable:'+observation['reason']] += 1
            continue
        truth = truths.get((observation['source_epoch'], observation['sequence']))
        if truth is None:
            failures['exact_epoch_sequence_truth_missing'] += 1
            continue
        if abs(observation['source_time_s']-truth['source_time_s']) > 1e-9:
            failures['source_time_mismatch'] += 1
            continue
        valid = [p for p in observation['observations'] if p['position_valid']]
        for p in observation['observations']:
            if not p['position_valid']:
                failures['position_rejected:'+p['reason']] += 1
        if not valid:
            continue
        if len(valid) >= 2:
            both_valid_sequences.add(observation['sequence'])
        try:
            points = np.asarray([to_world(p['position'], observation['frame_id'], truth) for p in valid])
        except ValueError as error:
            failures[str(error)] += 1
            continue
        actor_points = np.asarray([a['position_ros_m'] for a in truth['actors']])
        cost = np.linalg.norm(points[:, None, :2]-actor_points[None, :, :2], axis=2)
        obs_ids, actor_ids = linear_sum_assignment(cost)
        failures['extra_unassigned_observations'] += len(valid)-len(obs_ids)
        meshes = {}
        if topology is not None and truth.get('surface_file'):
            with np.load(truth_root/truth['surface_file']) as surface:
                if (int(surface['sequence']) != truth['sequence'] or
                        abs(float(surface['source_time_s'])-truth['source_time_s']) > 1e-9):
                    raise ValueError('surface_gt_time_mismatch')
                vertices = surface['vertices_ros_m'].copy()
            for actor_id in range(len(actor_points)):
                faces = topology['faces'][topology['face_actors'] == actor_id]
                meshes[actor_id] = trimesh.Trimesh(vertices=vertices, faces=faces, process=False)
        for oi, ai in zip(obs_ids, actor_ids):
            person, point, actor = valid[oi], points[oi], truth['actors'][ai]
            visible_tracks.add(person['track_id'])
            nearest_actors.add(actor['name'])
            row = dict(sequence=observation['sequence'], source_time_s=observation['source_time_s'],
                track_id=person['track_id'], evaluation_actor=actor['name'],
                anchor=person['anchor'], position_world_ros_m=point.tolist(),
                actor_origin_ros_m=actor['position_ros_m'],
                actor_origin_xy_offset_m=float(cost[oi, ai]),
                depth_m=person['depth_m'], source_age_s=observation['source_age_s'])
            if ai in meshes:
                mesh = meshes[ai]
                closest, distance, _ = trimesh.proximity.closest_point_naive(mesh, [point])
                row['nearest_surface_distance_3d_m'] = float(distance[0])
                row['nearest_surface_delta_xy_m'] = float(np.linalg.norm(point[:2]-closest[0, :2]))
                camera = np.asarray(truth['camera_position_ros_m'])
                direction = point-camera
                if np.linalg.norm(direction) > 0:
                    direction /= np.linalg.norm(direction)
                    locations, _, _ = mesh.ray.intersects_location([camera], [direction])
                    if len(locations):
                        intersection = locations[np.argmin(np.linalg.norm(locations-camera, axis=1))]
                        true_z = float((np.asarray(truth['rotation_world_optical']).T@(intersection-camera))[2])
                        row['posthoc_actor_ray_optical_z_m'] = true_z
                        row['torso_anchor_ray_z_error_m'] = person['depth_m']-true_z
                    else:
                        failures['valid_anchor_ray_misses_assigned_actor_surface'] += 1
            records.append(row)
    summary = dict(scope='offline exact-source evaluation only; no runtime or motion consumer',
        hardware_execution_ready=False, motion_authority=False,
        limitations=[
            'Ideal MuJoCo geometry is not D435 measurement accuracy or Pi5 performance.',
            'Visible torso surface differs from actor origin/body centre; origin offset is diagnostic bias.',
            'Per-frame Hungarian geometric pairing is evaluation association, never permanent identity.',
            'Skin geometry is exported at bounded source stride; no nearest-time substitution.',
            'Ray Z error includes torso ROI median support, projection, TF/estimator and depth association.',
            'Nearest-surface distance is unsigned and cannot alone prove correct person association.'],
        observation_messages=len(observations), evaluated_positions=len(records),
        simultaneous_two_valid_frames=len(both_valid_sequences),
        short_term_track_ids=sorted(visible_tracks), evaluated_actor_instances=sorted(nearest_actors),
        actor_origin_xy_offset_m=stats([r['actor_origin_xy_offset_m'] for r in records]),
        nearest_surface_distance_3d_m=stats([r['nearest_surface_distance_3d_m'] for r in records
                                            if 'nearest_surface_distance_3d_m' in r]),
        torso_anchor_ray_z_error_m=stats([r['torso_anchor_ray_z_error_m'] for r in records
                                         if 'torso_anchor_ray_z_error_m' in r]),
        exclusions_and_failures=dict(failures), no_acceptance_threshold_invented=True)
    output.mkdir(parents=True, exist_ok=True)
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    (output/'evaluated_positions.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    if records:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(1, 2, figsize=(10, 4), constrained_layout=True)
        for actor in sorted(nearest_actors):
            selected = [r for r in records if r['evaluation_actor'] == actor]
            xy = np.asarray([r['position_world_ros_m'] for r in selected])
            gt = np.asarray([r['actor_origin_ros_m'] for r in selected])
            axes[0].scatter(xy[:, 0], xy[:, 1], s=8, label=actor+' observed surface')
            axes[0].plot(gt[:, 0], gt[:, 1], ':', label=actor+' origin GT')
        axes[0].set(xlabel='world ROS x (m)', ylabel='world ROS y (m)', title='Surface anchors and actor origin GT')
        axes[0].axis('equal');axes[0].legend(fontsize=6)
        sampled = [r for r in records if 'torso_anchor_ray_z_error_m' in r]
        axes[1].scatter([r['source_time_s'] for r in sampled],
                        [r['torso_anchor_ray_z_error_m'] for r in sampled], s=12)
        axes[1].set(xlabel='source simulation time (s)', ylabel='anchor optical-Z discrepancy (m)',
                    title='Independent posed-skin ray evaluation')
        fig.savefig(output/'posthoc_evaluation.png', dpi=150)
        plt.close(fig)
    sensor_files = sorted(run.glob('sensor_*.npz'))
    if sensor_files:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
        detections_path = run/'detections.jsonl'
        detections = {r['sequence']:r for r in rows(detections_path)} if detections_path.is_file() else {}
        chosen = [sensor_files[i] for i in np.unique(np.linspace(0, len(sensor_files)-1,
                                                               min(4, len(sensor_files))).astype(int))]
        fig, axes = plt.subplots(len(chosen), 2, figsize=(10, 3.7*len(chosen)), squeeze=False,
                                 constrained_layout=True)
        for pair, path in zip(axes, chosen):
            with np.load(path) as sensor:
                sequence, t = int(sensor['sequence']), float(sensor['source_time_s'])
                pair[0].imshow(sensor['rgb'])
                for detection in detections.get(sequence, {}).get('boxes', []):
                    x0,y0,x1,y1 = detection['bbox']
                    pair[0].add_patch(Rectangle((x0,y0),x1-x0,y1-y0, fill=False,
                                               color='lime', linewidth=1))
                    pair[0].text(x0,y0, 'track '+str(detection['track_id']), color='lime', fontsize=7)
                pair[0].set_title(f'Actual rendered RGB + exact-source detector; seq {sequence}, t={t:.3f}s', fontsize=8)
                image = pair[1].imshow(np.ma.masked_invalid(sensor['depth_m']), cmap='turbo', vmin=.2,vmax=8.)
                pair[1].set_title('Paired virtual optical Z-depth (m); invalid masked', fontsize=8)
                fig.colorbar(image, ax=pair[1], fraction=.04)
                for axis in pair: axis.set_axis_off()
        fig.savefig(output/'paired_rgb_depth.png', dpi=150)
        plt.close(fig)
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    evaluate(args.run, args.output_dir)
