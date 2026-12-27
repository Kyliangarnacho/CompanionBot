#!/usr/bin/env python3
"""Exact-source post-hoc visibility and actual online consumer/costmap coverage.

Reconstructs the saved scene at each rendered acquisition and exact recorded
Costmap-status source horizon. No label interpolations and no sensor injection.
The stationary sustained case has one actor, so per-person adoption can be
checked without inventing a permanent tracker identity.
"""
import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from tools.verification.qualify_rgbd_surfaces import ArchivedSkins, route_pose, rows, stats
from tools.verification.observable_encounters import restore_robot, actor_depths, visibility
from tools.verification.qualify_rgbd_timeliness import consumer_facts
from tools.verification.analyze_social_reliability import analyze


def qualify(run, output, reuse_labels=None):
    import mujoco
    from companionbot_simulation.core.rgbd_scene import OnboardRGBDRenderer
    run=run.resolve()
    source=ArchivedSkins(run)
    if len(source.actors)!=1:
        raise ValueError('single_actor_sustained_qualification_required_no_invented_multiactor_identity')
    # MuJoCo advances double time by repeated += timestep. Multiplying a
    # nominal 16ms index is a different floating operation; that difference
    # can change float32 skinning at late horizons. Reproduce the actual
    # frozen 1ms additions, then require every saved skin vertex to be exact.
    dt=float(source.model.opt.timestep)
    if dt != .001:
        raise ValueError('frozen_one_ms_physics_required')
    max_time=max(t['source_time_s'] for t in source.truths.values())
    accumulated=np.r_[0.,np.cumsum(np.full(int(round(max_time/dt))+32,dt))]
    def pose_actors(source_s):
        t=float(accumulated[(int(round(source_s/dt))//16)*16])
        for actor,configuration in zip(source.actors,source.config['actors']):
            route=configuration['route'];times=[w['time_s'] for w in route]
            position=[float(np.interp(t,times,[w['position_ros_m'][i] for w in route])) for i in range(3)]
            yaw=float(np.interp(t,times,np.unwrap([w['yaw_rad'] for w in route])))
            index=max(0,min(len(route)-2,int(np.searchsorted(times,t,side='right')-1)))
            moving=t<times[-1] and np.linalg.norm(np.asarray(route[index+1]['position_ros_m'])-route[index]['position_ros_m'])>1e-9
            actor.set_pose(source.data,t,position,yaw,animate=moving)
    validation=[]
    for truth in source.truths.values():
        if not truth.get('surface_file'):
            continue
        pose_actors(truth['source_time_s']);mujoco.mj_forward(source.model,source.data)
        mujoco.mjv_updateSkin(source.model,source.data,source.scene)
        with np.load(source.root/truth['surface_file']) as original:
            delta=float(np.max(np.abs(np.asarray(source.scene.skinvert).reshape(-1,3)@source.c.T-original['vertices_ros_m'])))
        if delta != 0.:
            raise ValueError('exact_actual_phase_skin_validation_failed:'+str(truth['sequence']))
        validation.append(dict(sequence=truth['sequence'],source_time_s=truth['source_time_s'],max_vertex_delta_m=delta))
    if not validation:
        raise ValueError('no_saved_independent_skin_validation')
    detector={(r['source_epoch'],r['sequence']):r for r in rows(run/'detections.jsonl')}
    persons=sorted(rows(run/'persons.jsonl'),key=lambda r:r['arrival_host_s'])
    arrivals=[r['arrival_host_s'] for r in persons]
    captures={r['sequence']:r for r in json.loads((source.root/'captures.json').read_text())}
    statuses={name:rows(run/(name+'_status.jsonl')) for name in ('local','global')}
    physical={round(r['time_s']*1e9):r for r in rows(run/'simulation/truth_posthoc.jsonl')}
    geometry_cache={}
    renderer=OnboardRGBDRenderer(source.model,camera_config=source.config['camera_config'])
    records=[]
    def render_truth(truth):
        key=round(truth['source_time_s']*1e9)
        if key in geometry_cache:
            return geometry_cache[key]
        restore_robot(source,truth)
        source.data.time=truth['source_time_s']
        pose_actors(truth['source_time_s'])
        mujoco.mj_forward(source.model,source.data)
        camera_id=source.model.camera(renderer.config['name']).id
        camera_position=source.c@source.data.cam_xpos[camera_id]
        camera_delta=float(np.max(np.abs(camera_position-truth['camera_position_ros_m']))) if 'camera_position_ros_m' in truth else None
        if camera_delta is not None and camera_delta>1e-12:
            raise ValueError('restored_camera_not_exact_source_pose')
        reuse=Path(reuse_labels)/f"visibility_{truth['sequence']:06d}.npz" if reuse_labels is not None and 'sequence' in truth else None
        if reuse is not None and reuse.is_file():
            with np.load(reuse) as saved:
                if str(saved['source_epoch'])!=truth['source_epoch'] or int(saved['sequence'])!=truth['sequence'] or float(saved['source_time_s'])!=truth['source_time_s']:
                    raise ValueError('reused_exact_visibility_source_mismatch')
                index=saved['visible_actor_index'].copy()
            count=int(np.count_nonzero(index==0))
            record=dict(source_time_s=truth['source_time_s'],actors=[dict(actor_index=0,visible_pixels=count,
                visible=count>0,usable_view_diagnostic=count>=100)],camera_position_max_delta_m=camera_delta,
                reused_exact_native_label=str(reuse))
            geometry_cache[key]=(record,index)
            return geometry_cache[key]
        _,depth=renderer.render(source.data)
        skin=actor_depths(source.model,source.data,renderer,1)
        labels,index=visibility(depth,skin)
        # Keep complete independent labels as an artifact for acquisitions.
        record=dict(source_time_s=truth['source_time_s'],actors=labels,camera_position_max_delta_m=camera_delta)
        geometry_cache[key]=(record,index.copy())
        return geometry_cache[key]
    def snapshot_actor_tracks(epoch,sequence,index):
        detection=detector.get((epoch,sequence))
        tracks=set()
        visible=int(np.count_nonzero(index==0))
        if detection:
            for box in detection['boxes']:
                x,y,xx,yy=box['bbox']
                inside=index[max(0,int(np.ceil(y))):min(index.shape[0],int(np.floor(yy))+1),
                             max(0,int(np.ceil(x))):min(index.shape[1],int(np.floor(xx))+1)]
                # Evaluation association only: at least half of the independently
                # visible person's pixels lie in this detector box. This is
                # not fed to ByteTrack and does not certify permanent identity.
                if visible and np.count_nonzero(inside==0)/visible>=.5:
                    tracks.add(box['track_id'])
        return tracks
    matched_tracks={}
    try:
        for truth in sorted(source.truths.values(),key=lambda r:r['sequence']):
            sequence=truth['sequence'];record,index=render_truth(truth)
            tracks=snapshot_actor_tracks(truth['source_epoch'],sequence,index)
            matched_tracks[(truth['source_epoch'],sequence)]=tracks
            capture=captures[sequence]
            raw_path=source.root/f'sensor_frame_{sequence:06d}.npz'
            # Validate the actual visible label against independently saved
            # source depth where available, never against a later frame.
            saved_raw_visible_depth_agreement=None
            if raw_path.is_file():
                with np.load(raw_path) as raw:
                    mask=index==0
                    # Re-render depth already compared to isolated skin above;
                    # raw at a visible pixel must agree with actor-only depth.
                    restore_robot(source,truth)
                    skin=actor_depths(source.model,source.data,renderer,1)[0]
                    saved_raw_visible_depth_agreement=float(np.max(np.abs(raw['depth_m'][mask]-skin[mask]))) if mask.any() else None
                    if mask.any() and saved_raw_visible_depth_agreement>.01:
                        raise ValueError('actual_raw_not_same_reconstructed_visible_skin')
            position_rows=[r for r in persons if r['source_epoch']==truth['source_epoch'] and r['sequence']==sequence]
            actual_updates=[r for r in position_rows if r['consumer_valid'] and any(p['position_valid'] and p['track_id'] in tracks for p in r['observations'])]
            latest_index=bisect_right(arrivals,capture['acquisition_host_s'])-1
            latest=persons[latest_index] if latest_index>=0 else None
            fresh=False;reason='no_prior_complete_array'
            if latest is not None:
                host_age=capture['acquisition_host_s']-latest['acquisition_host_s']
                source_age=truth['source_time_s']-latest['source_time_s']
                prior_tracks=matched_tracks.get((latest['source_epoch'],latest['sequence']),set())
                fresh=bool(latest['consumer_valid'] and latest['source_epoch']==truth['source_epoch'] and
                    -.02<=host_age<=.2 and -.02<=source_age<=.2 and
                    any(p['position_valid'] and p['track_id'] in prior_tracks for p in latest['observations']))
                reason='fresh' if fresh else 'latest_array_invalid_stale_or_no_actor_association'
            row=dict(sequence=sequence,source_epoch=truth['source_epoch'],**record,
                actor_detection_track_ids=sorted(tracks),actual_consumer_valid_position_updates=len(actual_updates),
                consumer_fresh_at_this_acquisition=fresh,consumer_fresh_reason=reason,
                saved_raw_visible_depth_agreement_max_m=saved_raw_visible_depth_agreement)
            records.append(row)
            np.savez_compressed(output/f'visibility_{sequence:06d}.npz',visible_actor_index=index,
                source_epoch=truth['source_epoch'],sequence=sequence,source_time_s=truth['source_time_s'])
        costmaps={}
        for name,status_rows in statuses.items():
            evidence=[];missing=0
            for status in status_rows:
                ns=status.get('status_source_ns')
                if ns not in physical:
                    missing+=1;continue
                state=physical[ns]
                truth=dict(source_time_s=ns*1e-9,chassis_position_ros_m=state['position_ros'],
                           rotation_world_body=Rotation.from_euler('xyz',state['rpy_ros']).as_matrix().tolist())
                record,_=render_truth(truth)
                visible=record['actors'][0]['usable_view_diagnostic']
                sequence=int(status['sequence'])
                epochs={epoch for epoch,seq in matched_tracks if seq==sequence}
                actor_owned_snapshot=len(epochs)==1 and bool(matched_tracks.get((next(iter(epochs)),sequence),set()))
                fresh=bool(status['reason']=='fresh_surface' and int(status['surface_count'])==1 and actor_owned_snapshot)
                evidence.append(dict(source_ns=ns,sequence=sequence,visible=visible,
                                     fresh_surface=fresh,reason=status['reason']))
            denominator=sum(e['visible'] for e in evidence)
            numerator=sum(e['visible'] and e['fresh_surface'] for e in evidence)
            costmaps[name]=dict(exact_visibility_cycles=len(evidence),unavailable_exact_source_cycles=missing,
                visible_person_cycles=denominator,fresh_visible_person_cycles=numerator,
                per_visible_person_fresh_cycle_fraction=numerator/denominator if denominator else None,
                reasons=dict(Counter(e['reason'] for e in evidence)),evidence=evidence,
                semantics='Actual updateCosts status publish horizon, exact physical pose at that source; post-hoc single-actor ownership; not planner read time')
    finally:
        renderer.close()
    accounting,frames=analyze(run)
    usable=[r for r in records if r['actors'][0]['usable_view_diagnostic']]
    detections_visible=sum(bool(r['actor_detection_track_ids']) for r in usable)
    updates_visible=sum(r['actual_consumer_valid_position_updates']>0 for r in usable)
    freshness_visible=sum(r['consumer_fresh_at_this_acquisition'] for r in usable)
    valid_sources=[r['source_time_s'] for r in usable if r['actual_consumer_valid_position_updates']]
    summary=dict(scope=__doc__,run=str(run.relative_to(ROOT)),skin_validation=validation,
        visibility_samples=len(records),usable_visible_person_samples=len(usable),
        detector_associated_visible_person_samples=detections_visible,
        actual_position_updated_visible_person_samples=updates_visible,
        fresh_consumer_visible_person_capture_cycles=freshness_visible,
        fresh_consumer_visible_person_capture_fraction=freshness_visible/len(usable) if usable else None,
        visible_person_source_inter_update_gap_s=stats(np.diff(valid_sources)),
        visible_person_first_valid_source_s=valid_sources[0] if valid_sources else None,
        visible_person_last_valid_source_s=valid_sources[-1] if valid_sources else None,
        minimum_visible_pixels=min((r['actors'][0]['visible_pixels'] for r in usable),default=0),
        costmaps=costmaps,consumer=consumer_facts(persons,30.),
        frame_accounting=accounting['frame_accounting'],stage_latencies_s=accounting['stage_latencies_s'],
        event_coverage=accounting['event_coverage'],resources=accounting.get('resource_analysis',accounting.get('resources')),
        motion_qualified=False,ttl_s=.2,production_geometry='A',
        explicit_readiness_first_source_ns=None,
        canonical_after_readiness_per_visible_person_fresh_fraction=None,
        readiness_limitation='This recorded run saved final ACTIVE states but not their first observation time. All-cycle fractions include startup and finish grace; cannot substitute for canonical after-readiness fraction.',
        qualification='NOT_MOTION_QUALIFIED: canonical readiness-bound coverage unavailable; visible gaps and other gates remain failed',
        limitations=['Discrete exact acquisition/update horizons; no interpolation of unseen camera intervals.',
            'Actor/box pixel ownership is post-hoc; runtime never reads truth and no permanent identity is certified.',
            'Status publish horizon follows cell update and is not a planner lock/read certificate.',
            'RGB/depth ideal simulation does not certify real D435, Pi5, USB or physical safety.'])
    (output/'visibility.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    (output/'frame_accounting.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in frames))
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k not in ('skin_validation','costmaps','resources','stage_latencies_s','event_coverage','consumer')},indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output-dir',type=Path,required=True)
    parser.add_argument('--reuse-label-dir',type=Path)
    args=parser.parse_args();args.output_dir.mkdir(parents=True,exist_ok=False)
    qualify(args.run,args.output_dir,args.reuse_label_dir)
