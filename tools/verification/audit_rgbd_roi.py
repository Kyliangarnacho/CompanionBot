"""Offline measured-depth ROI ablation; never imported by runtime consumers.

Keeps the production depth/support gates. Exact-source posed skins provide an
independent surface check, never detection or identity input. Sequence zero is
the hypothesis frame and is excluded from the held-out quality summary.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh


def read_rows(path):
    return [json.loads(line) for line in path.read_text().splitlines() if line.strip()]


def summarize(values):
    a = np.asarray(values, dtype=float)
    return dict(count=len(a), rmse=float(np.sqrt(np.mean(a*a))),
                abs_p95=float(np.percentile(np.abs(a), 95)), maximum=float(np.max(np.abs(a)))) if len(a) else dict(count=0)


def sample(depth, box, roi):
    x, y, xx, yy = box
    w, h = xx-x, yy-y
    x0, x1 = int(np.ceil(x+roi[0]*w)), int(np.floor(x+roi[1]*w))
    y0, y1 = int(np.ceil(y+roi[2]*h)), int(np.floor(y+roi[3]*h))
    pixels = np.array([(u, v) for v in range(y0, y1+1, 2) for u in range(x0, x1+1, 2)])
    values = depth[pixels[:, 1], pixels[:, 0]]
    mask = np.isfinite(values) & (values >= .2) & (values <= 8.)
    a = values[mask]
    if len(a) < 12 or mask.mean() < .65:
        return dict(valid=False, reason='insufficient_valid_depth'), pixels, mask
    # Match native's upper median for even sample counts.
    median = float(np.partition(a, len(a)//2)[len(a)//2])
    residual = np.abs(a-median)
    mad = float(np.partition(residual, len(a)//2)[len(a)//2])
    support = float(np.mean(residual <= max(.08, .03*median)))
    valid = support >= .8 and mad <= .1
    return dict(valid=valid, reason='ok' if valid else 'ambiguous_depth_boundary',
                median_m=median, mad_m=mad, support_fraction=support,
                valid_fraction=float(mask.mean()), sample_count=len(a),
                pixel=[(x+xx)/2, y+(roi[2]+roi[3])/2*h]), pixels, mask


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=False)
    config = json.loads(args.config.read_text())
    root = args.run/'simulation/rgbd'
    detections = {r['sequence']: r for r in read_rows(args.run/'detections.jsonl')}
    truth = {r['sequence']: r for r in read_rows(root/'truth_posthoc.jsonl')}
    topology = np.load(root/'surface_topology_posthoc.npz')
    results = []
    for path in sorted(root.glob('sensor_frame_*.npz')):
        sensor = np.load(path)
        seq = int(sensor['sequence'])
        if seq not in detections:
            continue
        t = truth.get(seq, {})
        meshes = []
        if t.get('surface_file'):
            verts = np.load(root/t['surface_file'])['vertices_ros_m']
            for i in range(len(t['actors'])):
                faces = topology['faces'][topology['face_actors'] == i]
                meshes.append(trimesh.Trimesh(vertices=verts, faces=faces, process=False))
        for box in detections[seq]['boxes']:
            for policy in ('legacy', 'candidate'):
                roi = config[policy+'_roi_normalized']
                row, pixels, mask = sample(sensor['depth_m'], box['bbox'], roi)
                row.update(sequence=seq, track_id=box['track_id'], policy=policy,
                           hypothesis_frame=seq == config['first_frame_used_for_hypothesis_only_sequence'],
                           exact_source_surface_available=bool(meshes))
                if meshes and 'median_m' in row:
                    k = sensor['K']
                    camera = np.asarray(t['camera_position_ros_m'])
                    rotation = np.asarray(t['rotation_world_optical'])
                    u, v = row['pixel']
                    direction = rotation@np.array([(u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], 1.])
                    hits = []
                    for i, mesh in enumerate(meshes):
                        points, _, _ = mesh.ray.intersects_location([camera], [direction])
                        if len(points):
                            z = (points-camera)@rotation[:, 2]
                            hits.extend((float(zz), i) for zz in z if zz > 0)
                    if hits:
                        z, i = min(hits)
                        row['ray_surface_z_m'] = z
                        row['ray_z_error_m'] = row['median_m']-z
                        row['posthoc_actor_index'] = i
                    else:
                        row['ray_misses_all_actor_skins'] = True
                    # Audit a deterministic bounded subset of actual ROI pixels.
                    # Independent posed skins diagnose slope versus background;
                    # these labels never enter a runtime association algorithm.
                    indices = np.unique(np.linspace(0, len(pixels)-1, min(48, len(pixels))).astype(int))
                    uv = pixels[indices]
                    directions = np.column_stack(((uv[:, 0]-k[0, 2])/k[0, 0],
                        (uv[:, 1]-k[1, 2])/k[1, 1], np.ones(len(uv))))@rotation.T
                    nearest = {}
                    for mesh in meshes:
                        points, ray_ids, _ = mesh.ray.intersects_location(
                            np.tile(camera, (len(uv), 1)), directions)
                        for point, ray_id in zip(points, ray_ids):
                            zz = float((point-camera)@rotation[:, 2])
                            if zz > 0:
                                nearest[int(ray_id)] = min(nearest.get(int(ray_id), float('inf')), zz)
                    consistent, measured = [], []
                    for index, (uu, vv) in enumerate(uv):
                        zz = float(sensor['depth_m'][vv, uu])
                        if np.isfinite(zz): measured.append(zz)
                        if index in nearest and np.isfinite(zz):
                            consistent.append(abs(zz-nearest[index]) <= .01)
                    row['pixel_surface_audit'] = dict(sampled=len(uv),
                        actor_skin_ray_hits=len(nearest),
                        depth_agrees_with_skin_within_1cm=sum(consistent),
                        measured_z_range_m=[min(measured), max(measured)] if measured else None,
                        scope='at most48 exact-source ROI pixels; no all-frame visibility or identity certification')
                results.append(row)
    summary = dict(scope=__doc__, config_sha256=hashlib.sha256(args.config.read_bytes()).hexdigest(),
                   run=str(args.run), runtime_policy_changed=False, policies={})
    for policy in ('legacy', 'candidate'):
        selected = [r for r in results if r['policy'] == policy]
        heldout = [r for r in selected if not r['hypothesis_frame'] and r['valid']]
        summary['policies'][policy] = dict(candidates=len(selected), valid=sum(r['valid'] for r in selected),
            reasons=dict(Counter(r['reason'] for r in selected)),
            heldout_valid_positions=len(heldout), heldout_ray_z_error_m=summarize(
                [r['ray_z_error_m'] for r in heldout if 'ray_z_error_m' in r]),
            heldout_valid_without_exact_source_surface=sum(not r['exact_source_surface_available'] for r in heldout),
            heldout_valid_ray_misses=sum(r.get('ray_misses_all_actor_skins', False) for r in heldout))
    summary['promotion'] = 'NOT_QUALIFIED: sparse held-out surface evidence; no association/occlusion or motion coverage certification'
    (out/'rows.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in results))
    (out/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
