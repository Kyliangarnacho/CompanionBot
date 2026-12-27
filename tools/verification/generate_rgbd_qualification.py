#!/usr/bin/env python3
"""Fixed offline Bookstore measurement fixtures, with original RGB-only AI.

No physics integration or motion. Actor positions are fixture scene generation;
only rendered RGB enters the original YOLO/ByteTrack. Posed skins are exported
separately and consumed by the post-hoc evaluator after detector output exists.
"""
import argparse
import json
from pathlib import Path
import resource
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from tools.verification.qualify_rgbd_surfaces import (
    ArchivedSkins, evaluate_frame, sha, summarize_records,
)


def generate(config, output):
    import mujoco
    import torch
    from companionbot_simulation.core.rgbd_scene import OnboardRGBDRenderer
    from companionbot_perception.core.camera import ColorFrame
    from companionbot_perception.core.detection_stream import process_person_frame
    from companionbot_perception.core.person_detector import PersonDetector, PersonDetectorConfig
    from companionbot_perception.core.person_tracker import PersonTracker
    from companionbot_perception.core.ultralytics_bytetrack import UltralyticsByteTrackBackend

    source = ArchivedSkins(ROOT/config['archive_runs']['development'])
    base_truth = min(source.truths.values(), key=lambda r: r['sequence'])
    c, model, data = source.c, source.model, source.data
    joint = model.body('chassis').jntadr[0]
    address = model.jnt_qposadr[joint]
    data.qpos[address:address+3] = c.T@base_truth['chassis_position_ros_m']
    q = Rotation.from_matrix(c.T@np.asarray(base_truth['rotation_world_body'])@c).as_quat()
    data.qpos[address+3:address+7] = [q[3], *q[:3]]
    camera_path = json.loads((source.root/'rgbd_runtime.json').read_text())['camera_config']
    camera_config = json.loads(Path(camera_path).read_text())
    renderer = OnboardRGBDRenderer(model, camera_config=camera_path)
    torch.set_num_threads(2)
    detector = PersonDetector(PersonDetectorConfig(ROOT/'yolo26n.pt', 640, .25, 'cpu'))
    topology = np.load(source.root/'surface_topology_posthoc.npz')
    np.savez_compressed(output/'surface_topology_posthoc.npz',
        faces=topology['faces'], face_actors=topology['face_actors'])
    camera_id, body_id = model.camera(camera_config['name']).id, model.body('chassis').id
    all_rows, frame_manifest, detection_rows = [], [], []
    started, cpu = time.perf_counter(), time.process_time()
    try:
        for split in ('development', 'heldout'):
            for scene in config['independent_scenes'][split]:
                tracker = PersonTracker(UltralyticsByteTrackBackend())
                try:
                    for sequence, source_s in enumerate(config['independent_scenes']['animation_times_s']):
                        frame_id = scene['id']+'_'+str(sequence)
                        epoch = 'offline-qualification-'+scene['id']
                        data.time = source_s
                        for actor, pose in zip(source.actors, scene['actors']):
                            actor.set_pose(data, source_s, pose[:3], pose[3], animate=True)
                        mujoco.mj_forward(model, data)
                        contacts = [dict(geom1=model.geom(int(con.geom1)).name,
                            geom2=model.geom(int(con.geom2)).name, distance_m=float(con.dist))
                            for con in data.contact if con.dist < 0 and
                            ('actor' in model.geom(int(con.geom1)).name or
                             'actor' in model.geom(int(con.geom2)).name)]
                        acquired = time.perf_counter()
                        rgb, depth = renderer.render(data)
                        rendered = time.perf_counter()
                        # AI gets RGB only. Keep source host timing separate
                        # from the fixture's exact animation/source coordinate.
                        frame = ColorFrame(np.ascontiguousarray(rgb[:, :, ::-1]), sequence,
                            'mujoco:rgbd:'+epoch, camera_config['width'], camera_config['height'], rendered)
                        result = process_person_frame(frame, detector)
                        tracked = tracker.update(result)
                        if torch.get_num_threads() != 2:
                            torch.set_num_threads(2)
                        detection = dict(source_epoch=epoch, sequence=sequence, source_time_s=source_s,
                            raw_person_count=len(result.detections), boxes=[dict(track_id=t.track_id,
                                confidence=t.confidence, bbox=list(t.bbox_xyxy_px)) for t in tracked.tracks])
                        detection_rows.append(detection)
                        raw_file = frame_id+'_sensor.npz'
                        np.savez_compressed(output/raw_file, rgb=rgb, depth_m=depth,
                            K=np.asarray(camera_config['K']), sequence=sequence, source_epoch=epoch,
                            source_time_s=source_s)
                        truth = dict(source_epoch=epoch, sequence=sequence, source_time_s=source_s,
                            camera_position_ros_m=(c@data.cam_xpos[camera_id]).tolist(),
                            rotation_world_optical=(c@data.cam_xmat[camera_id].reshape(3, 3)@
                                np.diag([1., -1., -1.])).tolist(),
                            chassis_position_ros_m=(c@data.xpos[body_id]).tolist(),
                            rotation_world_body=(c@data.xmat[body_id].reshape(3, 3)@c.T).tolist(),
                            actors=[dict(name='fixture_actor_'+str(i),position_ros_m=pose[:3])
                                    for i, pose in enumerate(scene['actors'])])
                        vertices = np.asarray(renderer.renderer.scene.skinvert).reshape(-1, 3)@c.T
                        skin_file = frame_id+'_skin_posthoc.npz'
                        np.savez_compressed(output/skin_file, vertices_ros_m=vertices,
                            source_epoch=epoch, sequence=sequence, source_time_s=source_s)
                        import trimesh
                        meshes = [trimesh.Trimesh(vertices=vertices, faces=f, process=False) for f in source.faces]
                        frame_rows = evaluate_frame(dict(depth_m=depth, K=np.asarray(camera_config['K'])),
                            detection, truth, meshes, config['candidates'], output, frame_id)
                        for row in frame_rows:
                            row.update(split=split, scene_id=scene['id'], source_raw_file=raw_file)
                        all_rows.extend(frame_rows)
                        frame_manifest.append(dict(frame_id=frame_id, scene_id=scene['id'], split=split,
                            source_epoch=epoch, sequence=sequence, source_time_s=source_s,
                            actor_poses_ros=scene['actors'], camera_info=camera_config,
                            truth=truth, detected_boxes=len(detection['boxes']),
                            raw_person_count=detection['raw_person_count'],
                            raw_file=raw_file, raw_sha256=sha(output/raw_file),
                            skin_file=skin_file, skin_sha256=sha(output/skin_file),
                            negative_actor_proxy_contacts=contacts,
                            render_wall_s=rendered-acquired,
                            yolo_wall_s=result.detector_call_wall_time_s,
                            fixture_host_age_is_not_live_runtime_ttl=True))
                        print(json.dumps(dict(frame=frame_id, boxes=len(detection['boxes']))), flush=True)
                finally:
                    tracker.close()
    finally:
        renderer.close()
    summary = dict(schema_version=1, purpose=__doc__, model_sha256=sha(source.model_path),
        checkpoint_sha256=sha(ROOT/'yolo26n.pt'), frame_count=len(frame_manifest),
        split_summaries={split:summarize_records([r for r in all_rows if r['split'] == split])
                         for split in ('development','heldout')},
        frames=frame_manifest, wall_s=time.perf_counter()-started, process_cpu_s=time.process_time()-cpu,
        peak_process_rss_bytes=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss*1024,
        runtime_geometry_changed=False, social_motion_authorized=False,
        no_runtime_truth_input=True, live_ros_or_costmap_executed=False,
        limitations=[
            'Measurement fixtures are offline poses, not modified baseline navigation tasks.',
            'Fixed split has disjoint scene poses/yaws; only two animation phases and one avatar asset.',
            'ByteTrack association over two fixture frames cannot qualify interruption or real-person identity.',
            'No D435 material/noise/synchronization/USB or Pi5 thermal performance was measured.',
            'Ray/raster tolerance is diagnostic; original geometric and TTL thresholds remain unchanged.',
            'Static proxy contacts are disclosed; kinematic fixture geometry is not dynamic physical validity.'])
    (output/'rows.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in all_rows))
    (output/'detections.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in detection_rows))
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(dict(frames=len(frame_manifest), wall_s=summary['wall_s'],
        split_summaries=summary['split_summaries']), indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    generate(json.loads(args.config.read_text()), args.output_dir)
