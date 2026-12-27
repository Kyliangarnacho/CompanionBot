"""Read-only scene geometry preflight; never a social-motion experiment.

Samples the frozen candidate actor routes against the existing Bookstore
collision model using private MjData and mj_forward only. No GUI, physics step,
detector result, command, motion grant or live actor-GT input is produced.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

import mujoco
import numpy as np

from companionbot_simulation.core.visual_companion_scene import VisualCompanionActor
from companionbot_simulation.core.rgbd_scene import load_rgbd_camera
from companionbot_simulation.runtime.rgbd import RGBDSession


ROOT = Path(__file__).resolve().parents[2]


def lock(path):
    return {"path": str(path.relative_to(ROOT)), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}


def sample_times(actors):
    times = set()
    for actor in actors:
        route = actor["route"]
        for left, right in zip(route, route[1:]):
            times.update((float(left["time_s"]), float(right["time_s"])))
            if left["position_ros_m"] != right["position_ros_m"] or left["yaw_rad"] != right["yaw_rad"]:
                times.update(np.arange(left["time_s"], right["time_s"], .016).tolist())
    return sorted(times)


def pose(actor, time):
    route = actor["route"]
    times = [waypoint["time_s"] for waypoint in route]
    position = [float(np.interp(time, times, [point["position_ros_m"][i] for point in route])) for i in range(3)]
    yaw = float(np.interp(time, times, np.unwrap([point["yaw_rad"] for point in route])))
    index = max(0, min(len(route) - 2, int(np.searchsorted(times, time, side="right") - 1)))
    moving = time < times[-1] and route[index]["position_ros_m"] != route[index + 1]["position_ros_m"]
    return position, yaw, moving


def proxy_in_fov(position, yaw, camera):
    # A chosen 1.0m-high point is only a geometric FOV probe. It is neither
    # detector truth nor a claim of visible/unoccluded torso/body coverage.
    rotation = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                         [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    extrinsic = camera["camera_extrinsic"]
    origin = np.array([0., 0., .043]) + rotation @ np.array(extrinsic["translation_body_camera_m"])
    target = np.array(position) + np.array([0., 0., 1.0])
    optical = np.array(extrinsic["rotation_body_camera"]).T @ rotation.T @ (target - origin)
    if optical[2] <= 0:
        return False
    pixel = np.array(camera["K"]) @ optical
    return bool(0 <= pixel[0] / pixel[2] < camera["width"] and
                0 <= pixel[1] / pixel[2] < camera["height"] and
                camera["depth_min_m"] <= optical[2] <= camera["depth_max_m"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--model", type=Path, default=ROOT / "models/minisegway/social_navigation/results/shadow_final/simulation/rgbd_model.xml")
    args = parser.parse_args()
    output = args.output_dir.resolve(); output.mkdir(parents=True, exist_ok=True)
    scene_path = ROOT / "models/minisegway/social_navigation/config/scenarios.json"
    runtime_path = ROOT / "models/minisegway/rgbd_foundation/config/rgbd_runtime.json"
    scenes = json.loads(scene_path.read_text()); runtime = json.loads(runtime_path.read_text())
    camera_path = ROOT / runtime["camera_config"]
    camera = load_rgbd_camera(camera_path)
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    actors = [VisualCompanionActor(model, asset_dir=ROOT / runtime["character_asset_dir"],
                body_prefix="companion_actor_" if i == 0 else f"rgbd_actor{i}_") for i in range(2)]
    proxy_ids = [model.geom("companion_actor_contact_proxy").id, model.geom("rgbd_actor1_contact_proxy").id]
    robot_root = int(model.body_rootid[model.body("chassis").id]) if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis") >= 0 else 1
    rows = []
    for scene in scenes["scenarios"]:
        source = scene
        if "actor_script_ref" in scene:
            source = next(other for other in scenes["scenarios"] if other["id"] == scene["actor_script_ref"])
        configured = source["actor_routes_task_relative"]
        result = {"id": scene["id"], "motion_authorized": False,
            "actor_script_ref": scene.get("actor_script_ref"), "candidate_actor_count": len(configured),
            "geometric_fov_probe_definition": "1m high route point, robot fixed at origin, nominal body height .043m; ignores occlusion, detector, dynamic robot path and body silhouette"}
        if not configured:
            result.update(status="blocked_source_zero_actor_unsupported", sampled_configurations=0)
            rows.append(result); continue
        counts = {"actor_static": 0, "actor_actor": 0, "actor_fixed_spawn_robot": 0}
        first = {}
        fov_counts = {str(yaw): 0 for yaw in (0., np.pi / 2)}
        times = sample_times(configured)
        for time in times:
            for index, actor in enumerate(actors):
                if index < len(configured):
                    position, yaw, moving = pose(configured[index], time)
                    actor.set_pose(data, time, position, yaw, animate=moving)
                    for robot_yaw in (0., np.pi / 2):
                        fov_counts[str(robot_yaw)] += proxy_in_fov(position, robot_yaw, camera)
                else:
                    # Source model has two actor instances. The unused instance
                    # is displaced in this private diagnostic data only.
                    actor.set_pose(data, 0., [1000., 1000., 0.], 0., animate=False)
            mujoco.mj_forward(model, data)
            active = set(proxy_ids[:len(configured)])
            for contact in data.contact[:data.ncon]:
                one, two = int(contact.geom1), int(contact.geom2)
                if one not in active and two not in active:
                    continue
                if one in active and two in active:
                    kind = "actor_actor"
                else:
                    other = two if one in active else one
                    if model.geom(other).name == "floor":
                        continue
                    kind = "actor_fixed_spawn_robot" if model.body_rootid[model.geom_bodyid[other]] == robot_root else "actor_static"
                if contact.dist < 0:
                    counts[kind] += 1
                    first.setdefault(kind, {"source_time_s": time, "penetration_m": -float(contact.dist),
                        "geoms": [model.geom(one).name, model.geom(two).name]})
        result.update(status="blocked_static_actor_route_contact" if counts["actor_static"] or counts["actor_actor"] else "sampled_contact_proxy_routes_clear_other_gates_unqualified",
            sampled_configurations=len(times), moving_route_sampling_period_s=.016,
            negative_distance_contact_samples=counts, first_negative_contacts=first,
            fov_probe_samples_per_hypothetical_heading=len(times) * len(configured),
            fov_probe_in_frame_counts=fov_counts,
            continuous_collision_free_proof=False, posed_skin_static_clearance_checked=False,
            dynamic_robot_visibility_qualified=False, actual_detector_coverage_measured=False,
            narrow_aisle_width_measured=False)
        rows.append(result)
    empty_path = output / "zero_actor_fixture.json"
    empty_config = dict(runtime, actors=[])
    empty_path.write_text(json.dumps(empty_config, indent=2) + "\n")
    try:
        session = RGBDSession(empty_path, output / "zero_actor_fixture", epoch="static_preflight_only")
    except ValueError as error:
        zero_result = {"rejected": True, "reason": str(error)}
    else:
        session.close()
        zero_result = {"rejected": False, "reason": "unexpected_zero_actor_acceptance_review_required"}
    record = {"schema_version": 1, "scope": "private static MuJoCo forward-only diagnostic; no physics motion run, renderer, ROS or detector",
        "script": lock(Path(__file__)), "model": lock(args.model.resolve()),
        "scene_configuration": lock(scene_path), "runtime_configuration": lock(runtime_path), "camera": lock(camera_path),
        "interpreter": sys.executable, "mujoco_version": mujoco.__version__,
        "formal_social_motion_qualified": False, "zero_actor_source_probe": zero_result,
        "scenarios": rows,
        "remaining": ["actual moving-robot camera visibility and detector coverage", "full posed-skin/entity distance evaluation",
            "narrow-aisle measured free width", "social unavailable to existing authority integration",
            "STOP/CANCEL and independent MCU faults with actual Actions/people", "final-load physical braking"]}
    (output / "summary.json").write_text(json.dumps(record, indent=2) + "\n")
    print(json.dumps({"scenarios": len(rows), "statuses": {row["id"]: row["status"] for row in rows}, "zero_actor_source_probe": zero_result}))


if __name__ == "__main__":
    main()
