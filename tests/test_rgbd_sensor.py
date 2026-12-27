"""Contract and actual GL geometry tests for the ideal virtual RGB-D adapter."""
import json
from pathlib import Path
import struct

import numpy as np
import pytest

from companionbot_contracts.paths import repository_root
from companionbot_simulation.core.rgbd_scene import load_rgbd_camera, _rename_skin_bones
from companionbot_simulation.runtime.rgbd import RGBDSession

ROOT = repository_root()
CAMERA = ROOT/'models/minisegway/rgbd_foundation/config/rgbd_camera.json'
RUNTIME = ROOT/'models/minisegway/rgbd_foundation/config/rgbd_runtime.json'


def test_rgbd_contract_units_projection_and_no_hardware_claim():
    c = load_rgbd_camera(CAMERA)
    assert (c['width'], c['height'], c['frame_rate_hz']) == (640, 480, 8.)
    assert c['depth_encoding'] == '32FC1' and c['depth_unit_m'] == 1.
    assert c['K'][0][0] == c['K'][1][1] and not c['hardware_execution_ready']


def test_rgbd_rejects_non_metric_depth(tmp_path):
    c = json.loads(CAMERA.read_text())
    c['depth_unit_m'] = .001
    p = tmp_path/'bad.json'
    p.write_text(json.dumps(c))
    with pytest.raises(ValueError, match='rgbd_camera_contract'):
        load_rgbd_camera(p)


def test_rgbd_skinned_actor_clone_preserves_vertex_bytes(tmp_path):
    original = tmp_path/'original.skn'
    data = (struct.pack('<4i', 1, 0, 0, 1)+bytes(12)+
            b'companion_actor_bone_0'.ljust(40, b'\0')+bytes(28)+struct.pack('<i', 1)+bytes(8))
    original.write_bytes(data)
    target = tmp_path/'clone.skn'
    _rename_skin_bones(original, target, 'rgbd_actor1_')
    cloned = target.read_bytes()
    assert len(data) == len(cloned)
    assert cloned[:28] == data[:28] and cloned[68:] == data[68:]
    assert cloned[28:68].split(b'\0', 1)[0] == b'rgbd_actor1_bone_0'
    assert original.read_bytes() == data


def test_rgbd_rejects_unknown_or_truncated_skin(tmp_path):
    original = tmp_path/'bad.skn'
    original.write_bytes(struct.pack('<4i', 0, 0, 0, 1)+b'unknown'.ljust(40, b'\0')+bytes(32))
    with pytest.raises(ValueError, match='unexpected_skin_body'):
        _rename_skin_bones(original, tmp_path/'clone.skn', 'rgbd_actor1_')


def test_rgbd_session_has_no_motion_owner(tmp_path):
    source = RGBDSession(RUNTIME, tmp_path, epoch='unit')
    assert not hasattr(source, 'adapter') and not hasattr(source, 'controller')
    assert len(source.actors_config) >= 2
    source.close()
    evidence = json.loads((tmp_path/'rgbd_runtime.json').read_text())
    assert evidence['motion_authority'] is False


def test_rgbd_actual_render_depth_projection_and_snapshot_immutability():
    """Real headless GL, not actor oracle: known plane + separate pixel marker."""
    import mujoco
    from companionbot_simulation.core.rgbd_scene import OnboardRGBDRenderer
    model = mujoco.MjModel.from_xml_string('''<mujoco><visual>
      <global offwidth="640" offheight="480"/><quality offsamples="1"/>
      <map znear="0.001" zfar="100"/></visual><worldbody>
      <camera name="companion_rgbd" fovy="75"/>
      <light pos="0 0 0" dir="0 0 -1"/>
      <geom name="background" type="box" pos="0 0 -4.05" size="8 8 .05" rgba=".4 .4 .4 1"/>
      <geom name="pixel_marker" type="box" pos=".4 .2 -2.01" size=".03 .03 .01" rgba="1 0 0 1"/>
      <geom name="too_close" type="box" pos="-.03 -.03 -.11" size=".005 .005 .01" rgba="0 1 0 1"/>
      </worldbody></mujoco>''')
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    spec = int(mujoco.mjtState.mjSTATE_INTEGRATION)
    before = np.empty(mujoco.mj_stateSize(model, spec))
    mujoco.mj_getState(model, data, before, spec)
    renderer = OnboardRGBDRenderer(model, camera_config=CAMERA)
    try:
        rgb, depth = renderer.render(data)
        red = (rgb[:, :, 0] > rgb[:, :, 1]*2.) & (rgb[:, :, 0] > rgb[:, :, 2]*2.) & (rgb[:, :, 0] > 50)
        v, u = np.nonzero(red)
        assert len(u) > 20
        k = np.asarray(renderer.config['K'])
        assert abs(u.mean()-(k[0, 2]+k[0, 0]*.4/2.)) < 1.
        assert abs(v.mean()-(k[1, 2]-k[1, 1]*.2/2.)) < 1.
        # The visible side faces extend beyond Z=2. Test the known central
        # front-face pixel rather than falsely expecting the whole box flat.
        assert abs(float(depth[round(v.mean()), round(u.mean())])-2.) < 2e-5
        assert abs(float(depth[240, 320])-4.) < 2e-5
        green = (rgb[:, :, 1] > rgb[:, :, 0]*2.) & (rgb[:, :, 1] > rgb[:, :, 2]*2.) & (rgb[:, :, 1] > 50)
        assert green.any()
        # RGB edge antialiasing differs from MuJoCo's segmentation-assisted
        # depth pass. Assert an interior ray with unambiguous near geometry.
        near_u = round(k[0, 2]-k[0, 0]*.03/.1)
        near_v = round(k[1, 2]+k[1, 1]*.03/.1)
        assert green[near_v, near_u] and np.isnan(depth[near_v, near_u])
        after = np.empty_like(before)
        mujoco.mj_getState(model, data, after, spec)
        assert np.array_equal(before, after)
        assert rgb.shape[:2] == depth.shape == (480, 640)
        assert depth.dtype == np.float32
    finally:
        renderer.close()


def test_rgbd_physics_rtf_uses_two_boundary_reads_and_no_default_sampling(tmp_path):
    from types import SimpleNamespace
    from unittest.mock import patch
    from companionbot_simulation.runtime.spatial_session import SpatialSession
    session = SpatialSession.__new__(SpatialSession)
    session.output_dir = tmp_path
    session.rgbd = session.visual = session.viewer = session.stop = session.posthoc = None
    session.timing_trace = None  # This fixture deliberately bypasses __init__.
    session.factor, session.scan_period = 0., 100
    session._rgbd_last_physics_step = 10
    session.rgbd_physics_timing = {'first': None, 'last': None}
    sim = SimpleNamespace(data=SimpleNamespace(time=0.), step_index=0)
    with patch('companionbot_simulation.runtime.spatial_session.time.perf_counter',
               side_effect=[10.,10.009]) as clock:
        for step in range(1,11):
            sim.step_index, sim.data.time = step, step*.001
            session.physics_step(sim)
        assert clock.call_count == 2
    session.write_rgbd_physics_timing()
    result = json.loads((tmp_path/'rgbd_physics_timing.json').read_text())
    assert result['complete_boundary_coverage'] is True
    assert abs(result['real_time_factor']-1.) < 1e-12
    session.rgbd_physics_timing = None
    with patch('companionbot_simulation.runtime.spatial_session.time.perf_counter') as clock:
        session.physics_step(sim)
        assert clock.call_count == 0
