#!/usr/bin/env python3
"""Post-hoc classify fixed-camera static/robot occluders in existing raw frames.

One native geometry-ID render of the true empty counterpart suffices because
all twelve offline scenes use exactly the same frozen physical robot pose.
This does not apply to online drifting/moving robot poses.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from tools.verification.observable_encounters import restore_robot
from tools.verification.qualify_rgbd_surfaces import ArchivedSkins, rows, sha


def main():
    import mujoco
    from companionbot_simulation.core.rgbd_scene import OnboardRGBDRenderer
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--project-dir',type=Path,default=ROOT/'models/minisegway/observable_encounter_v1')
    a=p.parse_args();cfg=json.loads((a.project_dir/'config/encounters.json').read_text());base=a.project_dir/'results/encounters'
    source=ArchivedSkins(ROOT/cfg['reference_run']);truth=min(source.truths.values(),key=lambda x:x['sequence'])
    source.model=mujoco.MjModel.from_xml_path(str(base/'dev_empty/scene.xml'));source.data=mujoco.MjData(source.model)
    restore_robot(source,truth);mujoco.mj_forward(source.model,source.data)
    renderer=OnboardRGBDRenderer(source.model,camera_config=ROOT/cfg['camera_config'])
    try:
        renderer.render(source.data)
        renderer.renderer.enable_segmentation_rendering()
        segmented=renderer.renderer.render()
        renderer.renderer.disable_segmentation_rendering()
    finally:renderer.close()
    owners=np.zeros(segmented.shape[:2],dtype=np.uint8)
    for gid in range(source.model.ngeom):
        body=source.model.geom_bodyid[gid]
        while source.model.body_parentid[body]!=0:body=source.model.body_parentid[body]
        name=source.model.geom(gid).name
        code=3 if source.model.body(body).name=='chassis' else 1 if 'Bookshelf' in name else 2
        mask=(segmented[:,:,0]==gid)&(segmented[:,:,1]==int(mujoco.mjtObj.mjOBJ_GEOM))
        owners[mask]=code
    np.savez_compressed(a.project_dir/'results/fixed_camera_occluder_owners_posthoc.npz',owners=owners,
        native_geometry_segmentation=segmented,camera_pose_source_epoch=truth['source_epoch'],
        camera_pose_source_sequence=truth['sequence'])
    records=[];summaries=[]
    for scene in cfg['scenes']:
        dest=base/scene['id'];scene_records=[]
        for frame in rows(dest/'visibility.jsonl'):
            raw=np.load(dest/frame['rgbd_file']);post=np.load(dest/frame['posthoc_file']);skin=post['actor_depth_m'];full=raw['depth_m']
            matches=np.isfinite(skin)&np.isfinite(full)[None]&(np.abs(skin-full)<=.01)
            for actor in frame['actors']:
                idx=actor['actor_index'];hidden=np.isfinite(skin[idx])&np.isfinite(full)&(full<skin[idx]-.01)
                other=np.any(np.delete(matches,idx,axis=0),axis=0) if len(skin)>1 else np.zeros_like(full,dtype=bool)
                nonperson=hidden&~other
                counts={name:int((nonperson&(owners==code)).sum()) for code,name in [(0,'unresolved'),(1,'shelf'),(2,'other_static'),(3,'robot_self')]}
                if sum(counts.values())!=actor['static_or_robot_occluded_pixels']:raise ValueError('occlusion_count_not_exact')
                record=dict(scene=scene['id'],sequence=frame['sequence'],source_time_s=frame['source_time_s'],actor_index=idx,
                    visible_pixels=actor['visible_pixels'],other_person_occluded_pixels=actor['other_person_occluded_pixels'],
                    occluded_pixels=counts)
                scene_records.append(record);records.append(record)
        summaries.append(dict(scene=scene['id'],person_source_samples=len(scene_records),
            occluded_pixel_samples=dict(sum((Counter(r['occluded_pixels']) for r in scene_records),Counter())),
            source_samples_with_person_occlusion=sum(r['other_person_occluded_pixels']>0 for r in scene_records)))
    (a.project_dir/'results/occlusion_detail.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    (a.project_dir/'results/occlusion_summary.json').write_text(json.dumps(dict(scenes=summaries,
        source_model_sha256=sha(base/'dev_empty/scene.xml'),method='Native geometry-ID raster at identical fixed camera pose; person masks from independent actor-only depth; robot ancestry and shelf geom names from original model',
        meaning='Pixel-sample counts, not continuous occlusion duration or moving-camera certificate'),indent=2)+'\n')
    print(json.dumps(summaries,indent=2))

if __name__=='__main__':main()
