"""Passive RGB-D source adapter on the existing frozen physics observer.

The control thread only copies mjSTATE_INTEGRATION into a bounded latest slot.
The independent worker restores one private MjData, forwards once and renders
matching RGB/depth. It neither advances physics nor calls a motion owner.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import threading
import time

import numpy as np

from companionbot_contracts.paths import repository_root
from companionbot_simulation.core.rgbd_scene import load_rgbd_camera, prepare_rgbd_model, OnboardRGBDRenderer
from companionbot_simulation.core.visual_companion_scene import VisualCompanionActor


@dataclass(frozen=True)
class RGBDPacket:
    source_epoch: str
    sequence: int
    source_time_s: float
    acquisition_host_s: float
    read_complete_host_s: float
    sensorized_pitch_rad: float
    sensors_valid: bool
    rgb: np.ndarray
    depth_m: np.ndarray
    camera: dict


class RGBDSession:
    def __init__(self, config_path, output_dir, *, epoch, on_frame=None):
        self.path = Path(config_path).resolve()
        self.config = json.loads(self.path.read_text())
        if self.config.get('schema_version') != 1 or self.config.get('hardware_execution_ready') is not False:
            raise ValueError('invalid_rgbd_simulation_configuration')
        self.root = repository_root()
        self.camera_path = self.root/self.config['camera_config']
        self.camera = load_rgbd_camera(self.camera_path)
        self.output = Path(output_dir)
        self.output.mkdir(parents=True, exist_ok=True)
        self.epoch, self.on_frame = epoch, on_frame
        self.render_enabled = self.config.get('render_enabled', True)
        self.record_posthoc_truth = self.config.get('record_posthoc_truth', False)
        if not isinstance(self.render_enabled, bool) or not isinstance(self.record_posthoc_truth, bool):
            raise ValueError('invalid_rgbd_diagnostic_switch')
        self.truth_posthoc = []
        self.surface_stride = self.config.get('posthoc_surface_stride', 15)
        self.sensor_evidence_stride = self.config.get('sensor_evidence_stride', 0)
        if (isinstance(self.sensor_evidence_stride, bool) or not isinstance(self.sensor_evidence_stride, int)
                or self.sensor_evidence_stride < 0):
            raise ValueError('invalid_sensor_evidence_stride')
        if isinstance(self.surface_stride, bool) or not isinstance(self.surface_stride, int) or self.surface_stride < 1:
            raise ValueError('invalid_posthoc_surface_stride')
        self.actors_config = self.config['actors']
        if not 0 <= len(self.actors_config) <= 4:
            raise ValueError('bounded_rgbd_actor_count_required')
        names = set()
        for actor in self.actors_config:
            route = actor['route']
            if (actor['name'] in names or len(route) < 2 or route[0]['time_s'] != 0
                    or any(b['time_s'] <= a['time_s'] for a,b in zip(route,route[1:]))):
                raise ValueError('invalid_rgbd_actor_route')
            names.add(actor['name'])
            for waypoint in route:
                if len(waypoint['position_ros_m']) != 3 or not np.isfinite([
                        *waypoint['position_ros_m'], waypoint['time_s'], waypoint['yaw_rad']]).all():
                    raise ValueError('nonfinite_rgbd_actor_route')
        self._condition = threading.Condition()
        self._stop = False
        self._error = None
        self._worker = None
        self._pending_capture = None
        self.sequence = self.rendered_count = self.snapshots_overwritten = 0
        self.next_capture_s = 0.
        self.capture_rows = []
        self.snapshot_rows = []
        self._sensor_evidence = []
        self.cleanup_errors = []
        self.actors = []

    def prepare_model(self, source, destination):
        return prepare_rgbd_model(source, destination, asset_dir=self.root/self.config['character_asset_dir'],
                                  camera_config=self.camera_path, actor_count=len(self.actors_config))

    def setup(self, sim):
        import mujoco
        for index in range(len(self.actors_config)):
            self.actors.append(VisualCompanionActor(sim.model,
                asset_dir=self.root/self.config['character_asset_dir'],
                body_prefix='companion_actor_' if index == 0 else 'rgbd_actor'+str(index)+'_'))
        self._state_spec = int(mujoco.mjtState.mjSTATE_INTEGRATION)
        size = mujoco.mj_stateSize(sim.model, self._state_spec)
        self._pending_state, self._render_state = np.empty(size), np.empty(size)
        if self.render_enabled:
            self._worker = threading.Thread(target=self._render_loop, args=(sim.model,), name='onboard-rgbd-renderer')
            self._worker.start()
        self.physics_step(sim)

    def physics_step(self, sim):
        if sim.step_index % 16:
            return
        t = float(sim.data.time)
        for actor, configuration in zip(self.actors, self.actors_config):
            route = configuration['route']
            times = [w['time_s'] for w in route]
            position = [float(np.interp(t, times, [w['position_ros_m'][i] for w in route])) for i in range(3)]
            yaw = float(np.interp(t, times, np.unwrap([w['yaw_rad'] for w in route])))
            index = max(0, min(len(route)-2, int(np.searchsorted(times, t, side='right')-1)))
            moving = t < times[-1] and np.linalg.norm(np.asarray(route[index+1]['position_ros_m'])-
                                                      route[index]['position_ros_m']) > 1e-9
            actor.set_pose(sim.data, t, position, yaw, animate=moving)

    def observe(self, context, *, sensors_valid, control_sequence):
        if not self.render_enabled:
            return
        if self._error is not None:
            raise RuntimeError('rgbd_renderer_failed:'+self._error)
        source = float(context['time_s'])
        # 15Hz does not divide 500Hz. Release at the first control horizon at or
        # after each rational deadline: period jitter <=2ms, actual stamp kept.
        if source + 1e-12 < self.next_capture_s:
            return
        self.next_capture_s = (self.sequence+1)/self.camera['frame_rate_hz']
        import mujoco
        sim, estimate = context['sim'], context['estimate_after']
        before, cpu_before = time.perf_counter(), time.thread_time()
        with self._condition:
            if self._stop:
                raise RuntimeError('rgbd_source_closed')
            if not math.isclose(float(sim.data.time), source, rel_tol=0., abs_tol=1e-9):
                raise ValueError('rgbd_snapshot_sensor_horizon_mismatch')
            if self._pending_capture is not None:
                self.snapshots_overwritten += 1
                self.snapshot_rows.append(dict(sequence=self._pending_capture[0],
                    event='snapshot_superseded', host_s=time.perf_counter()))
            mujoco.mj_getState(sim.model, sim.data, self._pending_state, self._state_spec)
            self._pending_capture = (self.sequence, source, before, float(estimate.theta_hat_rad),
                                     bool(sensors_valid), time.perf_counter()-before, time.thread_time()-cpu_before)
            self._condition.notify()
        self.sequence += 1
        self.snapshot_rows.append(dict(sequence=self.sequence-1, source_time_s=source,
            event='snapshot_acquired', acquisition_host_s=before))

    def _render_loop(self, model):
        import mujoco
        renderer = None
        try:
            data = mujoco.MjData(model)
            renderer = OnboardRGBDRenderer(model, camera_config=self.camera_path)
            if self.record_posthoc_truth:
                from companionbot_contracts.spatial_geometry import load_spatial_geometry
                truth_rotation = load_spatial_geometry().mj_to_ros
                truth_camera_id = model.camera(self.camera['name']).id
                truth_body_id = model.body('chassis').id
                faces, face_actors = [], []
                for skin_id in range(model.nskin):
                    start, size = int(model.skin_faceadr[skin_id]), int(model.skin_facenum[skin_id])
                    faces.append(np.asarray(model.skin_face).reshape(-1, 3)[start:start+size]+
                                 int(model.skin_vertadr[skin_id]))
                    name = model.skin(skin_id).name
                    actor_index = next((i for i in range(1,len(self.actors))
                                        if name.startswith('rgbd_actor'+str(i)+'_')), 0)
                    face_actors.extend([actor_index]*size)
                surface_topology = dict(faces=np.concatenate(faces) if faces else np.empty((0, 3), dtype=np.int32),
                                        face_actors=np.asarray(face_actors, dtype=np.int32))
                np.savez_compressed(self.output/'surface_topology_posthoc.npz', **surface_topology)
            while True:
                with self._condition:
                    self._condition.wait_for(lambda: self._stop or self._pending_capture is not None)
                    if self._stop:
                        break
                    metadata = self._pending_capture
                    self._pending_capture = None
                    self._pending_state, self._render_state = self._render_state, self._pending_state
                sequence, source, acquired, pitch, valid, snapshot_wall, snapshot_cpu = metadata
                started, cpu_started = time.perf_counter(), time.thread_time()
                mujoco.mj_setState(model, data, self._render_state, self._state_spec)
                if not math.isclose(float(data.time), source, rel_tol=0., abs_tol=1e-9):
                    raise ValueError('rgbd_restored_snapshot_time_mismatch')
                mujoco.mj_forward(model, data)
                if self.record_posthoc_truth:
                    # Independent one-way evidence sink. None of these fields
                    # enter RGBDPacket, ROS metadata, detection or geometry.
                    c, camera_id, body_id = truth_rotation, truth_camera_id, truth_body_id
                    self.truth_posthoc.append(dict(source_epoch=self.epoch, sequence=sequence, source_time_s=source,
                        camera_position_ros_m=(c@data.cam_xpos[camera_id]).tolist(),
                        rotation_world_optical=(c@data.cam_xmat[camera_id].reshape(3, 3)@
                                                np.diag([1., -1., -1.])).tolist(),
                        chassis_position_ros_m=(c@data.xpos[body_id]).tolist(),
                        rotation_world_body=(c@data.xmat[body_id].reshape(3, 3)@c.T).tolist(),
                        actors=[dict(name=config['name'],
                            position_ros_m=(c@data.mocap_pos[actor.collision_id]).tolist())
                            for actor,config in zip(self.actors, self.actors_config)]))
                rgb, depth = renderer.render(data)
                read_complete = time.perf_counter()
                rgb.setflags(write=False)
                depth.setflags(write=False)
                packet = RGBDPacket(self.epoch, sequence, source, acquired, read_complete,
                                    pitch, valid, rgb, depth, self.camera)
                self.capture_rows.append(dict(sequence=sequence, source_time_s=source,
                    acquisition_host_s=acquired, read_complete_host_s=read_complete,
                    snapshot_wall_s=snapshot_wall, snapshot_cpu_s=snapshot_cpu,
                    queue_age_s=started-acquired, acquisition_to_ready_s=read_complete-acquired,
                    renderer_thread_cpu_s=time.thread_time()-cpu_started,
                    sensorized_pitch_rad=pitch, sensors_valid=valid,
                    color_depth_source_skew_s=0., **renderer.last_timing))
                if self.rendered_count == 0:
                    np.savez_compressed(self.output/'first_sensor_frame.npz', rgb=rgb, depth_m=depth,
                                        K=np.asarray(self.camera['K']), source_time_s=source)
                self.rendered_count += 1
                if self.on_frame is not None:
                    self.on_frame(packet)
                if self.sensor_evidence_stride and sequence % self.sensor_evidence_stride == 0:
                    # Diagnostic-only, bounded immutable references. Compression
                    # belongs after the worker stops, outside sensor deadlines.
                    # A full audit must report this extra retained memory.
                    if len(self._sensor_evidence) >= 64:
                        raise RuntimeError('sensor_evidence_capacity_exceeded')
                    self._sensor_evidence.append((sequence, source, rgb, depth))
                if self.record_posthoc_truth and sequence % self.surface_stride == 0:
                    # Separate physical mesh evidence for offline anchor error;
                    # never submitted to the packet/ROS perception consumer.
                    export_started, export_cpu = time.perf_counter(), time.thread_time()
                    surface_file = 'surface_posthoc_'+str(sequence).zfill(6)+'.npz'
                    np.savez_compressed(self.output/surface_file,
                        vertices_ros_m=np.asarray(renderer.renderer.scene.skinvert).reshape(-1, 3)@truth_rotation.T,
                        sequence=sequence, source_time_s=source)
                    self.truth_posthoc[-1]['surface_file'] = surface_file
                    self.capture_rows[-1]['posthoc_surface_export_wall_s'] = time.perf_counter()-export_started
                    self.capture_rows[-1]['posthoc_surface_export_thread_cpu_s'] = time.thread_time()-export_cpu
        except BaseException as error:
            self._error = repr(error)
        finally:
            if renderer is not None:
                try:
                    renderer.close()
                except Exception as error:
                    self.cleanup_errors.append(repr(error))

    def close(self):
        with self._condition:
            self._stop = True
            self._condition.notify_all()
        if self._worker is not None:
            self._worker.join(timeout=10.)
            if self._worker.is_alive():
                self.cleanup_errors.append('rgbd_renderer_failed_to_stop')
        if self._error is not None:
            self.cleanup_errors.append(self._error)
        for sequence, source, rgb, depth in self._sensor_evidence:
            np.savez_compressed(self.output/('sensor_frame_'+str(sequence).zfill(6)+'.npz'),
                rgb=rgb, depth_m=depth, K=np.asarray(self.camera['K']),
                sequence=sequence, source_time_s=source)
        (self.output/'captures.json').write_text(json.dumps(self.capture_rows, indent=2)+'\n')
        (self.output/'snapshot_events.json').write_text(json.dumps(self.snapshot_rows, indent=2)+'\n')
        if self.record_posthoc_truth:
            (self.output/'truth_posthoc.jsonl').write_text(
                ''.join(json.dumps(row)+'\n' for row in self.truth_posthoc))
        (self.output/'rgbd_runtime.json').write_text(json.dumps(dict(
            configuration=str(self.path), camera_config=str(self.camera_path),
            render_enabled=self.render_enabled, record_posthoc_truth=self.record_posthoc_truth,
            attempted_captures=self.sequence, rendered_count=self.rendered_count,
            snapshots_overwritten=self.snapshots_overwritten,
            pending_on_shutdown=self._pending_capture is not None,
            renderer_worker_stopped=self._worker is None or not self._worker.is_alive(),
            snapshot_api='mjSTATE_INTEGRATION getState/setState + private mj_forward',
            color_depth_source_skew_s=0., sensor_model='mujoco_ideal_rgbd',
            depth_encoding='32FC1', depth_unit_m=1., motion_authority=False,
            cleanup_errors=self.cleanup_errors, hardware_execution_ready=False), indent=2)+'\n')
        if self.cleanup_errors:
            raise RuntimeError('rgbd_cleanup_failed:'+','.join(self.cleanup_errors))
