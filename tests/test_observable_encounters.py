"""Independent per-person labels and truly empty RGB-D scene support."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from tools.verification.observable_encounters import visibility, skin_actor
from companionbot_contracts.paths import repository_root


def test_visibility_separates_occlusion_ambiguity_and_out_of_view():
    full=np.array([[2.,2.,1.,np.nan]],dtype=np.float32)
    skin=np.array([[[2.,3.,2.,np.nan]],[[np.nan,2.,2.,np.nan]]],dtype=np.float32)
    r,labels=visibility(full,skin)
    assert labels.tolist()==[[0,1,-1,-1]]
    assert r[0]['visible_pixels']==1 and r[0]['other_person_occluded_pixels']==1
    assert r[0]['static_or_robot_occluded_pixels']==1
    assert r[1]['visible_pixels']==1 and r[1]['static_or_robot_occluded_pixels']==1
    tied,index=visibility(np.array([[2.]]),np.array([[[2.]],[[2.]]]))
    assert index[0,0]==-1 and all(x['ambiguous_person_depth_pixels']==1 for x in tied)
    empty,index=visibility(full,np.empty((0,1,4)))
    assert empty==[] and np.all(index==-1)


def test_empty_rgbd_overlay_has_camera_and_original_plant_without_actor(tmp_path):
    import mujoco
    from companionbot_simulation.core.rgbd_scene import prepare_rgbd_model
    from companionbot_simulation.runtime.rgbd import RGBDSession
    root=repository_root()
    source=root/'models/minisegway/spatial_runtime_integrity/results/stability_campaign/run_01_60s/simulation/indoor_model.xml'
    target=prepare_rgbd_model(source,tmp_path/'empty.xml',
        asset_dir=root/'.venv/assets/visual_companion_gazebo/derived',
        camera_config=root/'models/minisegway/rgbd_foundation/config/rgbd_camera.json',actor_count=0)
    original=mujoco.MjModel.from_xml_path(str(source));empty=mujoco.MjModel.from_xml_path(str(target))
    assert empty.nskin==0 and empty.nmocap==original.nmocap
    assert empty.nbody==original.nbody and empty.ngeom==original.ngeom
    assert empty.nq==original.nq and empty.nv==original.nv
    np.testing.assert_array_equal(empty.body_mass,original.body_mass)
    np.testing.assert_array_equal(empty.body_inertia,original.body_inertia)
    assert empty.camera('companion_rgbd').id>=0
    assert all('actor' not in empty.body(i).name for i in range(empty.nbody))
    provenance=json.loads(target.with_suffix('.json').read_text())
    assert provenance['actor_count']==0 and provenance['actor_simulation'].startswith('none:')
    config=json.loads((root/'models/minisegway/rgbd_foundation/config/rgbd_runtime.json').read_text());config['actors']=[]
    path=tmp_path/'runtime.json';path.write_text(json.dumps(config))
    session=RGBDSession(path,tmp_path/'session',epoch='empty');session.close()
    assert session.actors_config==[]


def test_fixed_scenes_have_all_six_classes_and_hashes():
    from tools.verification.qualify_rgbd_surfaces import sha
    root=repository_root();config=json.loads((root/'models/minisegway/observable_encounter_v1/config/encounters.json').read_text())
    for split in ['development','heldout']:
        scenes=[s for s in config['scenes'] if s['split']==split]
        assert len(scenes)==6 and len({s['kind'] for s in scenes})==6
        for s in scenes:
            assert sha(root/s['runtime_config'])==s['runtime_config_sha256']
            actors=json.loads((root/s['runtime_config']).read_text())['actors']
            assert (not actors)==(s['kind']=='empty')
            assert all(a['route'][-1]['time_s']==40 for a in actors)


def test_kinematic_static_penetration_is_caught_without_contact_shortcut():
    import mujoco
    from tools.verification.observable_encounters import CollisionAudit
    model=mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
      <geom name="shelf" type="box" size=".3 .3 1" pos="0 0 1"/>
      <body name="companion_actor_collision" mocap="true">
        <geom name="companion_actor_contact_proxy" type="capsule" size=".2 .65" pos="0 0 .85"/>
      </body></worldbody></mujoco>''')
    data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    assert len(data.contact)==0
    audit=CollisionAudit(model);audit.update(data,0.)
    assert not audit.report()['collision_free']
    assert audit.report()['penetration_examples'][0]['obstacle']=='shelf'
