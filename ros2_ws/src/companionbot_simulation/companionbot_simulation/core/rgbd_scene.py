"""Ideal registered RGB-D virtual sensor; the observation is rendered geometry.

This adapter owns no motion, localization or target labels. Upstream MuJoCo
Renderer converts reverse-Z OpenGL depth to optical-axis metres; do not apply a
second buffer conversion. RGB and depth are read from one unchanged MjvScene.
"""
import copy
import hashlib
import json
from pathlib import Path
import struct
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

from companionbot_contracts.paths import repository_root
from companionbot_simulation.core.visual_companion_scene import (
    load_character_assets, load_visual_camera, prepare_visual_companion_model,
)


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_rgbd_camera(path):
    camera = load_visual_camera(path)
    if (camera.get('sensor_kind') != 'ideal_rendered_rgbd'
            or camera.get('depth_encoding') != '32FC1'
            or camera.get('depth_unit_m') != 1.
            or not 0 < camera['depth_min_m'] < camera['depth_max_m']
            or not np.isfinite([camera['depth_min_m'], camera['depth_max_m'], camera['frame_rate_hz']]).all()
            or not 0 < camera['frame_rate_hz'] <= 30):
        raise ValueError('invalid_rgbd_camera_contract')
    return camera


def _rename_skin_bones(source, destination, prefix):
    """Rename the standard SKN's fixed 40-byte body names, preserving geometry.

    Original and cloned derived meshes stay in the ignored asset cache. This
    reads the official SKN layout, not the source COLLADA/calibration algorithm.
    """
    data = bytearray(Path(source).read_bytes())
    nv, nt, nf, nb = struct.unpack_from('<4i', data)
    if min(nv, nt, nf, nb) < 0:
        raise ValueError('invalid_skin_counts')
    offset = 16 + nv*12 + nt*8 + nf*12
    for _ in range(nb):
        old = bytes(data[offset:offset+40]).split(b'\0', 1)[0].decode('ascii')
        if not old.startswith('companion_actor_bone_'):
            raise ValueError('unexpected_skin_body_name')
        new = (prefix + old[len('companion_actor_'):]).encode('ascii')
        if len(new) >= 40:
            raise ValueError('skin_body_name_too_long')
        data[offset:offset+40] = new + b'\0'*(40-len(new))
        count = struct.unpack_from('<i', data, offset+68)[0]
        if count < 0:
            raise ValueError('invalid_skin_influence_count')
        offset += 72 + count*8
    if offset != len(data):
        raise ValueError('invalid_skin_byte_count')
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_bytes(data)


def prepare_rgbd_model(source, destination, *, asset_dir, camera_config, actor_count):
    """Reuse the frozen Bookstore overlay and original Gazebo actor assets."""
    if not 0 <= actor_count <= 4:
        raise ValueError('bounded_rgbd_actor_count_required')
    camera = load_rgbd_camera(camera_config)
    result = prepare_visual_companion_model(source, destination, asset_dir=asset_dir,
                                            camera_config=camera_config)
    if actor_count == 0:
        # A real empty negative has no hidden/offscreen person or collision
        # proxy. Keep the same camera overlay and all original plant bodies.
        tree = ET.parse(result)
        root = tree.getroot()
        world = root.find('worldbody')
        for body in list(world):
            if body.get('name', '').startswith('companion_actor_'):
                world.remove(body)
        deformable = root.find('deformable')
        for skin in list(deformable):
            if skin.get('name', '').startswith('companion_actor_'):
                deformable.remove(skin)
        tree.write(result, encoding='unicode')
        snapshot = result.with_suffix('.json')
        provenance = json.loads(snapshot.read_text())
        provenance.update(actor_count=0, actor_simulation='none: true empty RGB-D scene')
        snapshot.write_text(json.dumps(provenance, indent=2)+'\n')
        return result
    if actor_count == 1:
        return result
    cache, manifest = load_character_assets(asset_dir)
    # Local derivative cache, not repository geometry and never upstream edits.
    clone_cache = repository_root()/'.venv/assets/rgbd_foundation/derived'/manifest['lock_sha256'][:16]
    tree = ET.parse(result)
    root = tree.getroot()
    original = ET.parse(cache/'character.xml').getroot()
    clone_hashes = {}
    for index in range(1, actor_count):
        prefix = 'rgbd_actor'+str(index)+'_'
        for body in original.find('worldbody'):
            clone = copy.deepcopy(body)
            for item in clone.iter():
                for key in ('name', 'body'):
                    if item.get(key, '').startswith('companion_actor_'):
                        item.set(key, prefix+item.get(key)[len('companion_actor_'):])
            root.find('worldbody').append(clone)
        for skin in original.find('deformable'):
            clone = copy.deepcopy(skin)
            clone.set('name', prefix+skin.get('name')[len('companion_actor_'):])
            original_skin = Path(skin.get('file'))
            cloned_skin = clone_cache/(prefix+original_skin.name)
            _rename_skin_bones(original_skin, cloned_skin, prefix)
            clone.set('file', str(cloned_skin))
            root.find('deformable').append(clone)
            clone_hashes[str(cloned_skin)] = {'source_sha256': _sha(original_skin),
                                              'sha256': _sha(cloned_skin)}
    tree.write(result, encoding='unicode')
    result.with_suffix('.rgbd.json').write_text(json.dumps({
        'source_model_sha256': _sha(source), 'camera_config_sha256': _sha(camera_config),
        'actor_count': actor_count, 'actor_asset_lock_sha256': manifest['lock_sha256'],
        'clone_cache': str(clone_cache), 'cloned_skins': clone_hashes,
        'plant_changes': [], 'purpose': 'virtual RGB-D sensor geometry only',
        'hardware_execution_ready': False}, indent=2)+'\n')
    return result


class OnboardRGBDRenderer:
    """Single GL owner; matching RGB and optical Z-depth from one scene update."""
    def __init__(self, model, *, camera_config):
        import mujoco
        self.config = load_rgbd_camera(camera_config)
        self.renderer = mujoco.Renderer(model, height=self.config['height'], width=self.config['width'])
        self.owner_thread = threading.get_native_id()
        self.option = mujoco.MjvOption()
        self.option.geomgroup[3:6] = 0
        self.option.skingroup[2] = 1
        self.near_m = float(model.vis.map.znear*model.stat.extent)
        self.far_m = float(model.vis.map.zfar*model.stat.extent)
        if not 0 < self.near_m < self.far_m:
            raise ValueError('invalid_rgbd_projection_clipping')
        self.last_timing = {}

    def render(self, data):
        import mujoco
        if threading.get_native_id() != self.owner_thread:
            raise RuntimeError('rgbd_gl_owner_thread_mismatch')
        before = time.perf_counter()
        self.renderer.update_scene(data, camera=self.config['name'], scene_option=self.option)
        for name, key in (('shadows', mujoco.mjtRndFlag.mjRND_SHADOW),
                          ('reflections', mujoco.mjtRndFlag.mjRND_REFLECTION)):
            if name in self.config.get('render_flags', {}):
                self.renderer.scene.flags[key] = self.config['render_flags'][name]
        updated = time.perf_counter()
        self.renderer.disable_depth_rendering()
        rgb = self.renderer.render()
        rgb_ready = time.perf_counter()
        self.renderer.enable_depth_rendering()
        try:
            # Official render() includes inverse projection and vertical flip.
            depth_m = self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()
        depth_ready = time.perf_counter()
        lower = max(self.near_m, self.config['depth_min_m'])
        upper = min(self.far_m*(1.-1e-6), self.config['depth_max_m'])
        invalid = ~np.isfinite(depth_m) | (depth_m <= lower) | (depth_m >= upper)
        depth_m[invalid] = np.nan
        self.last_timing = dict(scene_update_s=updated-before,
            color_render_s=rgb_ready-updated, depth_render_s=depth_ready-rgb_ready,
            pair_render_s=depth_ready-before, near_clip_m=self.near_m,
            far_clip_m=self.far_m, invalid_fraction=float(invalid.mean()))
        return rgb, depth_m

    def close(self):
        if threading.get_native_id() != self.owner_thread:
            raise RuntimeError('rgbd_gl_owner_thread_mismatch')
        self.renderer.close()
