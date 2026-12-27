#!/usr/bin/env python3
"""Fixed A/B/C on all saved dynamic encounter RGB-D frames; post-hoc only."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.verification.audit_rgbd_roi import sample
from tools.verification.encounter_rgbd_geometry import component_candidate, sha, statistics
from tools.verification.qualify_rgbd_surfaces import overlaps


def evaluate(configuration, scenes, inputs, output):
    records, scene_summaries = [], []
    for scene in scenes['scenes']:
        directory = inputs/scene['id']
        detections = [json.loads(line) for line in (directory/'detections.jsonl').read_text().splitlines()]
        for detection in detections:
            sequence = detection['sequence']
            prefix = f'frame_{sequence:06d}'
            with np.load(directory/(prefix+'_sensor.npz')) as sensor:
                depth, k = sensor['depth_m'], sensor['K']
                if str(sensor['source_epoch']) != detection['source_epoch'] or float(sensor['source_time_s']) != detection['source_time_s']:
                    raise ValueError('exact_sensor_detection_source_mismatch')
                candidates = []
                # Sensor-only algorithms all execute before any truth read.
                for index, box in enumerate(detection['boxes']):
                    overlap = any(j != index and overlaps(box['bbox'], other['bbox'])
                                  for j, other in enumerate(detection['boxes']))
                    for policy, roi in (('A',[.30,.70,.20,.65]), ('B',[.35,.65,.20,.45]), ('C',None)):
                        begin = time.perf_counter()
                        if policy == 'C':
                            result, pixels, mask = component_candidate(depth, box['bbox'], configuration['candidate_C'])
                        else:
                            result, pixels, mask = sample(depth, box['bbox'], roi)
                        candidates.append((box, policy, result, pixels, mask, overlap, time.perf_counter()-begin))
                with np.load(directory/(prefix+'_posthoc.npz')) as truth:
                    if str(truth['source_epoch']) != detection['source_epoch'] or int(truth['sequence']) != sequence:
                        raise ValueError('exact_truth_source_mismatch')
                    labels = truth['visible_actor_index']
                    skin_depth = truth['actor_depth_m']
                    for box, policy, result, pixels, mask, overlap, elapsed in candidates:
                        selected = pixels[mask]
                        identities = labels[selected[:,1],selected[:,0]]
                        counts = Counter(int(i) for i in identities if i >= 0)
                        dominant = counts.most_common(1)[0] if counts else (-1,0)
                        purity = dominant[1]/len(selected) if len(selected) else 0.
                        visible_anchor, error, xyz_error, anchor_actor = False, None, None, -1
                        if result.get('pixel') is not None:
                            u, v = result['pixel']
                            # A/B are unsampled projected rays. Keep this
                            # independent nearest-raster reference explicit.
                            uu, vv = int(round(u)), int(round(v))
                            anchor_actor = int(labels[vv,uu])
                            visible_anchor = anchor_actor >= 0
                            if visible_anchor:
                                error = result['median_m']-float(skin_depth[anchor_actor,vv,uu])
                                xyz_error = abs(error)*float(np.linalg.norm([(u-k[0,2])/k[0,0],(v-k[1,2])/k[1,1],1.]))
                        row = dict(scene=scene['id'], kind=scene['kind'], split=scene['split'],
                            source_epoch=detection['source_epoch'], sequence=sequence,
                            source_time_s=detection['source_time_s'], track_id=box['track_id'],
                            policy=policy, valid=result['valid'] and not overlap,
                            reason='overlapping_detections' if overlap else result['reason'],
                            surface_gate=result, selected_pixels=len(selected),
                            selected_visible_dominant_actor_fraction=purity,
                            support_actor_counts=dict(counts), anchor_actor_index=anchor_actor,
                            anchor_visible=visible_anchor, anchor_reference='nearest raster skin pixel; A/B ray has <=0.5px rounding',
                            anchor_optical_z_error_m=error, anchor_3d_error_m=xyz_error,
                            independent_intended_permanent_identity_known=False,
                            no_runtime_truth_input=True, computation_wall_s=elapsed)
                        records.append(row)
        scene_summaries.append(dict(scene=scene['id'], split=scene['split'], kind=scene['kind'],
                                   frames=len(detections), boxes=sum(len(d['boxes']) for d in detections)))
    summary = dict(scope=__doc__, scenes=scene_summaries, splits={}, runtime_geometry_changed=False,
                   production='A', candidate_promoted=False, candidate_count=1,
                   candidate_rejection_already_frozen_from_prior_independent_quality=True)
    for split in ('development','heldout'):
        summary['splits'][split] = {}
        for policy in ('A','B','C'):
            group = [r for r in records if r['split']==split and r['policy']==policy]
            accepted = [r for r in group if r['valid']]
            summary['splits'][split][policy] = dict(candidates=len(group), accepted=len(accepted),
                reasons=dict(Counter(r['reason'] for r in group)),
                accepted_anchor_not_visible=sum(not r['anchor_visible'] for r in accepted),
                accepted_below_point99_surface_purity=sum(r['selected_visible_dominant_actor_fraction']<.99 for r in accepted),
                accepted_multiple_person_support=sum(len(r['support_actor_counts'])>1 for r in accepted),
                optical_z_error_m=statistics([r['anchor_optical_z_error_m'] for r in accepted if r['anchor_optical_z_error_m'] is not None]),
                relative_3d_error_m=statistics([r['anchor_3d_error_m'] for r in accepted if r['anchor_3d_error_m'] is not None]),
                computation_wall_s=statistics([r['computation_wall_s'] for r in group]))
    summary['negative_empty_scene'] = [s for s in scene_summaries if s['kind']=='empty']
    adoption=[]
    for scene in scenes['scenes']:
        visibility=[json.loads(line) for line in (inputs/scene['id']/'visibility.jsonl').read_text().splitlines()]
        for actor in sorted({a['actor_index'] for frame in visibility for a in frame['actors']}):
            frames=[f for f in visibility if any(a['actor_index']==actor and a['usable_view_diagnostic'] for a in f['actors'])]
            for policy in ('A','B','C'):
                accepted=correct=0
                for frame in frames:
                    candidates=[r for r in records if r['scene']==scene['id'] and r['sequence']==frame['sequence'] and r['policy']==policy]
                    accepted+=any(r['valid'] and r['anchor_actor_index']==actor for r in candidates)
                    correct+=any(r['valid'] and r['anchor_actor_index']==actor and
                        r['selected_visible_dominant_actor_fraction']>=.99 and
                        r['anchor_optical_z_error_m'] is not None and abs(r['anchor_optical_z_error_m'])<=.01 for r in candidates)
                adoption.append(dict(scene=scene['id'],split=scene['split'],kind=scene['kind'],actor_index=actor,policy=policy,
                    usable_visible_source_samples=len(frames),accepted_anchor_owned_source_samples=accepted,
                    independently_pure_anchor_source_samples=correct,
                    correct_surface_sample_adoption_fraction=correct/len(frames) if frames else None))
    summary['per_person_sample_adoption']=adoption
    summary['limitations'] = ['Offline frames use exact independently rendered labels; timing is not an online runtime latency.',
        'Tracker remains original; actor pixel identity is post-hoc ownership, not certified permanent identity.',
        'Surface depth describes visible skin; no center, occupancy, uncertainty calibration or entity hardware precision.',
        'A/B anchor raster references add up to half-pixel discretization; full online contracts remain separately evaluated.']
    (output/'rows.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--scenes',type=Path,required=True)
    parser.add_argument('--input-dir',type=Path,required=True)
    parser.add_argument('--output-dir',type=Path,required=True)
    args=parser.parse_args();args.output_dir.mkdir(parents=True,exist_ok=False)
    evaluate(json.loads(args.config.read_text()),json.loads(args.scenes.read_text()),args.input_dir,args.output_dir)
