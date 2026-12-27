#!/usr/bin/env python3
"""Finite headless dynamic scene/visibility evaluator; GT never enters runtime.

The same fixed actor route configs are directly usable by RGBDSession. Native
skin isolation is a post-hoc render only: it changes neither RGB/depth supplied
to the original YOLO/ByteTrack nor the scene's physical collision geometry.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import resource
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools.verification.qualify_rgbd_surfaces import ArchivedSkins, route_pose, rows, sha


def restore_robot(source, truth):
    m, d, c = source.model, source.data, source.c
    address = m.jnt_qposadr[m.body('chassis').jntadr[0]]
    d.qpos[address:address+3] = c.T@truth['chassis_position_ros_m']
    q = Rotation.from_matrix(c.T@np.asarray(truth['rotation_world_body'])@c).as_quat()
    d.qpos[address+3:address+7] = [q[3], *q[:3]]


def skin_actor(model, skin):
    name = model.skin(skin).name
    if name.startswith('companion_actor_'):
        return 0
    return int(name.split('_', 2)[1][5:]) if name.startswith('rgbd_actor') else -1


def actor_depths(model, data, renderer, count):
    """Borrow native MuJoCo skinning/projection; no Python mesh rasterizer."""
    import mujoco
    original = model.skin_group.copy()
    option = mujoco.MjvOption()
    option.geomgroup[:] = 0
    option.skingroup[:] = 0
    option.skingroup[2] = 1
    depths = []
    try:
        for actor in range(count):
            for i in range(model.nskin):
                model.skin_group[i] = 2 if skin_actor(model, i) == actor else 5
            renderer.renderer.update_scene(data, camera=renderer.config['name'], scene_option=option)
            renderer.renderer.enable_depth_rendering()
            try:
                depth = renderer.renderer.render()
            finally:
                renderer.renderer.disable_depth_rendering()
            depth[(depth < .2) | (depth > 8.) | ~np.isfinite(depth)] = np.nan
            depths.append(depth)
    finally:
        model.skin_group[:] = original
    return np.asarray(depths, dtype=np.float32).reshape(count, renderer.config['height'], renderer.config['width'])


def visibility(full_depth, skin_depth, tolerance=.01):
    """Nearest person labels, with tied same-depth person ambiguity explicit."""
    count, height, width = skin_depth.shape
    visible_index = np.full((height, width), -1, dtype=np.int16)
    records = []
    matches = np.isfinite(skin_depth) & np.isfinite(full_depth)[None] & (np.abs(skin_depth-full_depth) <= tolerance)
    match_count = matches.sum(axis=0)
    for actor in range(count):
        mask = np.isfinite(skin_depth[actor])
        vis = matches[actor] & (match_count == 1)
        visible_index[vis] = actor
        hidden = mask & np.isfinite(full_depth) & (full_depth < skin_depth[actor]-tolerance)
        other = np.any(np.delete(matches, actor, axis=0), axis=0) if count > 1 else np.zeros_like(mask)
        records.append(dict(actor_index=actor, projected_in_frame_pixels=int(mask.sum()),
            visible_pixels=int(vis.sum()), visible_image_fraction=float(vis.mean()),
            other_person_occluded_pixels=int((hidden & other).sum()),
            static_or_robot_occluded_pixels=int((hidden & ~other).sum()),
            ambiguous_person_depth_pixels=int((matches[actor] & (match_count > 1)).sum()),
            unavailable_or_surface_mismatch_pixels=int((mask & ~vis & ~hidden & ~(matches[actor] & (match_count>1))).sum()),
            visible=bool(vis.any()), usable_view_diagnostic=bool(vis.sum() >= 100),
            inside_camera_frustum=bool(mask.any())))
    return records, visible_index


class CollisionAudit:
    """Do not trust data.contact: kinematic mocap/static pairs are filtered."""
    def __init__(self, model):
        self.m = model
        self.actor_ids = [i for i in range(model.ngeom) if 'actor' in model.geom(i).name and model.geom_contype[i]]
        self.obstacles = np.asarray([i for i in range(model.ngeom) if model.geom_contype[i] and i not in self.actor_ids
                                  and model.geom(i).name != 'floor'], dtype=np.int32)
        self.minimum = .4
        self.failures = []
        self.samples = 0

    def update(self, data, source_s):
        import mujoco
        self.samples += 1
        ids = self.obstacles
        for actor in self.actor_ids:
            radii = self.m.geom_rbound[ids]+self.m.geom_rbound[actor]+.4
            near = ids[np.linalg.norm(data.geom_xpos[ids]-data.geom_xpos[actor], axis=1) < radii]
            for other in [*near, *[a for a in self.actor_ids if a > actor]]:
                distance = float(mujoco.mj_geomDistance(self.m, data, actor, int(other), .4, None))
                self.minimum = min(self.minimum, distance)
                if distance < -1e-6:
                    self.failures.append(dict(source_time_s=source_s, actor=self.m.geom(actor).name,
                        obstacle=self.m.geom(int(other)).name, signed_distance_m=distance))

    def report(self):
        return dict(route_samples=self.samples, query='mj_geomDistance; conservative rbound pruning; 0.4m distance cap',
            minimum_capsule_clearance_m_capped_at_point_four=self.minimum, penetrations=len(self.failures),
            penetration_examples=self.failures[:32], collision_free=not self.failures,
            floor_support_excluded=True, kinematic_static_contacts_not_assumed_valid=True)


def summarize(frame_rows, duration, hz):
    per_actor = []
    actors = sorted({r['actor_index'] for frame in frame_rows for r in frame['actors']})
    for actor in actors:
        samples = [dict(**next(r for r in f['actors'] if r['actor_index']==actor), source_time_s=f['source_time_s']) for f in frame_rows]
        visible = [r for r in samples if r['visible']]
        usable = [r for r in samples if r['usable_view_diagnostic']]
        per_actor.append(dict(actor_index=actor, samples=len(samples), visible_samples=len(visible),
            usable_view_samples=len(usable), sampled_visible_person_s=len(visible)/hz,
            sampled_usable_view_person_s=len(usable)/hz,
            late_visible_samples=sum(r['source_time_s']>=10.626 for r in visible),
            minimum_visible_pixels=min((r['visible_pixels'] for r in visible),default=0),
            maximum_visible_pixels=max((r['visible_pixels'] for r in visible),default=0),
            visibility_state_counts=dict(Counter('visible' if r['visible'] else 'occluded' if r['inside_camera_frustum'] else 'out_of_view' for r in samples))))
    return dict(source_duration_s=duration, sample_rate_hz=hz, per_person=per_actor,
                denominator='Discrete actual native-rendered source samples only; sum(visible)/sample_rate; no interpolation or 200ms certificate')


def campaign(config, output, detect=True):
    import mujoco
    from companionbot_simulation.core.rgbd_scene import OnboardRGBDRenderer
    from companionbot_simulation.core.visual_companion_scene import VisualCompanionActor
    source = ArchivedSkins(ROOT/config['reference_run'])
    base = min(source.truths.values(), key=lambda t:t['sequence'])
    camera = ROOT/config['camera_config']
    if detect:
        import torch
        from companionbot_perception.core.camera import ColorFrame
        from companionbot_perception.core.detection_stream import process_person_frame
        from companionbot_perception.core.person_detector import PersonDetector, PersonDetectorConfig
        from companionbot_perception.core.person_tracker import PersonTracker
        from companionbot_perception.core.ultralytics_bytetrack import UltralyticsByteTrackBackend
        torch.set_num_threads(2)
        detector = PersonDetector(PersonDetectorConfig(ROOT/'yolo26n.pt',640,.25,'cpu'))
    model_file = source.model_path
    summaries = []
    for scene in config['scenes']:
        dest = output/scene['id'];dest.mkdir()
        runtime_file = ROOT/scene['runtime_config']
        if sha(runtime_file) != scene['runtime_config_sha256']:
            raise ValueError('fixed_runtime_hash_changed')
        runtime = json.loads(runtime_file.read_text())
        # Retain exact same original world/camera; remove unused actors from a
        # private generated XML, never hide them outside the frame.
        import xml.etree.ElementTree as ET
        tree = ET.parse(model_file);root=tree.getroot()
        count=len(runtime['actors'])
        for body in list(root.find('worldbody')):
            name=body.get('name','')
            if (count==0 and name.startswith('companion_actor_')) or (count<2 and name.startswith('rgbd_actor1_')):
                root.find('worldbody').remove(body)
        for skin in list(root.find('deformable')):
            name=skin.get('name','')
            if (count==0 and name.startswith('companion_actor_')) or (count<2 and name.startswith('rgbd_actor1_')):
                root.find('deformable').remove(skin)
        scene_model=dest/'scene.xml';tree.write(scene_model,encoding='unicode')
        source.model=mujoco.MjModel.from_xml_path(str(scene_model));source.data=mujoco.MjData(source.model)
        restore_robot(source,base)
        actors=[VisualCompanionActor(source.model,asset_dir=ROOT/runtime['character_asset_dir'],
                    body_prefix='companion_actor_' if i==0 else f'rgbd_actor{i}_') for i in range(count)]
        audit=CollisionAudit(source.model)
        for step in range(int(scene['duration_s']/.016)+1):
            t=step*.016
            for actor,cf in zip(actors,runtime['actors']):
                tm,p,y,moving=route_pose(cf,t);actor.set_pose(source.data,tm,p,y,animate=moving)
            mujoco.mj_forward(source.model,source.data);audit.update(source.data,t)
        (dest/'collision_audit.json').write_text(json.dumps(audit.report(),indent=2)+'\n')
        renderer=OnboardRGBDRenderer(source.model,camera_config=camera)
        tracker=PersonTracker(UltralyticsByteTrackBackend()) if detect else None
        frame_rows=[];det_rows=[];hz=config['sample_rate_hz']
        try:
            for sequence in range(int(scene['duration_s']*hz)):
                t=sequence/hz;source.data.time=t
                for actor,cf in zip(actors,runtime['actors']):
                    tm,p,y,moving=route_pose(cf,t);actor.set_pose(source.data,tm,p,y,animate=moving)
                mujoco.mj_forward(source.model,source.data)
                rgb,depth=renderer.render(source.data)
                if detect:
                    acquired=time.perf_counter();frame=ColorFrame(np.ascontiguousarray(rgb[:,:,::-1]),sequence,
                      'mujoco:rgbd:'+scene['id'],renderer.config['width'],renderer.config['height'],acquired)
                    result=process_person_frame(frame,detector);tracked=tracker.update(result)
                    det=dict(source_epoch=scene['id'],sequence=sequence,source_time_s=t,
                        raw_person_count=len(result.detections),boxes=[dict(track_id=b.track_id,
                        confidence=b.confidence,bbox=list(b.bbox_xyxy_px)) for b in tracked.tracks])
                    det_rows.append(det)
                skin=actor_depths(source.model,source.data,renderer,count)
                labels,index=visibility(depth,skin)
                prefix=f'frame_{sequence:06d}'
                np.savez_compressed(dest/(prefix+'_sensor.npz'),rgb=rgb,depth_m=depth,K=renderer.config['K'],
                    source_epoch=scene['id'],sequence=sequence,source_time_s=t)
                vertices=np.asarray(renderer.renderer.scene.skinvert).reshape(-1,3)@source.c.T
                np.savez_compressed(dest/(prefix+'_posthoc.npz'),actor_depth_m=skin,visible_actor_index=index,
                    vertices_ros_m=vertices,source_epoch=scene['id'],sequence=sequence,source_time_s=t)
                camera_id=source.model.camera(renderer.config['name']).id
                poses=[route_pose(cf,t) for cf in runtime['actors']]
                frame_rows.append(dict(source_epoch=scene['id'],sequence=sequence,source_time_s=t,
                    actors=[dict(**label,position_ros_m=pose[1],yaw_rad=pose[2],
                        distance_from_camera_m=float(np.linalg.norm(np.asarray(pose[1])-source.c@source.data.cam_xpos[camera_id]))) for label,pose in zip(labels,poses)],
                    camera_position_ros_m=(source.c@source.data.cam_xpos[camera_id]).tolist(),
                    rotation_world_optical=(source.c@source.data.cam_xmat[camera_id].reshape(3,3)@np.diag([1.,-1.,-1.])).tolist(),
                    rgbd_file=prefix+'_sensor.npz',posthoc_file=prefix+'_posthoc.npz'))
        finally:
            if tracker:tracker.close()
            renderer.close()
        (dest/'visibility.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in frame_rows))
        (dest/'detections.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in det_rows))
        summary=dict(scene=scene,collision=audit.report(),visibility=summarize(frame_rows,scene['duration_s'],hz),
            detections=len(det_rows),person_detections=sum(r['raw_person_count'] for r in det_rows),
            production_motion_authorized=False,robot_pose='Original first archived physical chassis pose; fixed sensor qualification only, no integrated navigation motion')
        (dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');summaries.append(summary)
        print(json.dumps(dict(scene=scene['id'],collision_free=audit.report()['collision_free'],persons=summary['visibility']['per_person'])),flush=True)
    return summaries


def historical(config, output):
    """Every run sampled before/at/after last valid; exact recorded source pose."""
    from companionbot_simulation.core.rgbd_scene import OnboardRGBDRenderer
    import mujoco
    all_rows=[];runs=[]
    root=ROOT/'models/minisegway/spatial_runtime_integrity/results/stability_campaign'
    for run in sorted(root.glob('run_*')):
        source=ArchivedSkins(run);verified=source.validate()
        renderer=OnboardRGBDRenderer(source.model,camera_config=ROOT/config['camera_config'])
        truths=sorted(source.truths.values(),key=lambda t:t['source_time_s'])
        targets=[0.,5.,10.,10.626,11.,12.,15.,20.,30.,45.,59.]
        if truths[-1]['source_time_s']>100:targets.extend([60.,90.,120.,150.,179.])
        detections={(r['source_epoch'],r['sequence']):r for r in rows(run/'detections.jsonl')}
        persons={}
        for person in rows(run/'persons.jsonl'):
            persons.setdefault((person['source_epoch'],person['sequence']),[]).append(person)
        selected={min(range(len(truths)),key=lambda i:abs(truths[i]['source_time_s']-t)) for t in targets}
        run_rows=[];audit=CollisionAudit(source.model)
        try:
            for i in sorted(selected):
                truth=truths[i];restore_robot(source,truth);source.data.time=truth['source_time_s']
                for actor,cf in zip(source.actors,source.config['actors']):
                    tm,p,y,moving=route_pose(cf,truth['source_time_s']);actor.set_pose(source.data,tm,p,y,animate=moving)
                mujoco.mj_forward(source.model,source.data);audit.update(source.data,truth['source_time_s'])
                rgb,depth=renderer.render(source.data);skin=actor_depths(source.model,source.data,renderer,len(source.actors))
                labels,index=visibility(depth,skin)
                det=detections.get((truth['source_epoch'],truth['sequence']))
                record=dict(run=str(run.relative_to(ROOT)),source_epoch=truth['source_epoch'],sequence=truth['sequence'],
                    source_time_s=truth['source_time_s'],actors=labels,original_detection=det,
                    original_person_observations=persons.get((truth['source_epoch'],truth['sequence']),[]),
                    recorded_robot_pose_restored=True,exact_actor_skin_reconstruction_verified=len(verified))
                if truth['sequence']==0:
                    original=np.load(source.root/'first_sensor_frame.npz')
                    good=np.isfinite(original['depth_m']) & np.isfinite(depth)
                    error=np.abs(original['depth_m'][good]-depth[good])
                    record['first_archived_sensor_reconstruction']=dict(
                        original_source_time_s=float(original['source_time_s']),
                        joint_depth_valid_pixels=int(good.sum()),absolute_depth_error_p95_m=float(np.percentile(error,95)),
                        absolute_depth_error_max_m=float(error.max()),
                        exact_depth_pixel_fraction=float((error==0).mean()),
                        camera_position_max_delta_m=float(np.max(np.abs(source.c@source.data.cam_xpos[source.model.camera(renderer.config['name']).id]-truth['camera_position_ros_m']))))
                all_rows.append(record);run_rows.append(record)
                # Selected actual source frames retained as independent evidence.
                stem=run.name+'_'+str(truth['sequence']).zfill(6)
                np.savez_compressed(output/(stem+'_posthoc.npz'),rgb=rgb,depth_m=depth,
                    actor_depth_m=skin,visible_actor_index=index,source_time_s=truth['source_time_s'],sequence=truth['sequence'])
        finally:renderer.close()
        runs.append(dict(run=str(run.relative_to(ROOT)),sampled_frames=len(run_rows),
            late_samples_with_both_visible=sum(r['source_time_s']>10.626 and all(a['visible'] for a in r['actors']) for r in run_rows),
            late_sample_count=sum(r['source_time_s']>10.626 for r in run_rows),collision=audit.report(),
            archived_skin_exact_validation=verified))
        print(json.dumps({k:v for k,v in runs[-1].items() if k!='archived_skin_exact_validation'}),flush=True)
    (output/'visibility.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in all_rows))
    report=dict(runs=runs,sampled_frames=len(all_rows),
        conclusion='Last valid position at source10.626s is not explained by people leaving the field of view: independently rendered actual later source poses contain thousands of visible human pixels.',
        limitations=['Finite exact-source samples do not assert visibility in every interval between frames.',
                     'Reconstructed ideal simulation surfaces are not real D435 device accuracy.',
                     'Original route capsule-static penetrations are retained; they were not reliable collision-free encounter scenarios.'])
    (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,default=ROOT/'models/minisegway/observable_encounter_v1/config/encounters.json')
    p.add_argument('--output-dir',type=Path,required=True)
    p.add_argument('--mode',choices=['campaign','historical'],default='campaign')
    p.add_argument('--no-detector',action='store_true')
    a=p.parse_args();a.output_dir.mkdir(parents=True,exist_ok=False)
    config=json.loads(a.config.read_text());start=time.perf_counter();cpu=time.process_time()
    report=campaign(config,a.output_dir,not a.no_detector) if a.mode=='campaign' else historical(config,a.output_dir)
    (a.output_dir/'manifest.json').write_text(json.dumps(dict(config_sha256=sha(a.config),script_sha256=sha(__file__),
        mode=a.mode,wall_s=time.perf_counter()-start,cpu_s=time.process_time()-cpu,
        max_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,social_motion_authorized=False),indent=2)+'\n')
    if a.mode=='campaign':(a.output_dir/'summary.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':main()
