"""Verify offline surface/origin semantics against independent analytic box GT."""
import json
import numpy as np
import trimesh

from tools.verification.evaluate_rgbd_posthoc import evaluate


def test_surface_anchor_error_does_not_become_actor_center_accuracy(tmp_path):
    truth_root = tmp_path/'simulation/rgbd'
    truth_root.mkdir(parents=True)
    mesh = trimesh.creation.box(extents=[.2, .5, 1.], transform=trimesh.transformations.translation_matrix([2., 0., 1.]))
    np.savez_compressed(truth_root/'surface_topology_posthoc.npz', faces=mesh.faces,
                        face_actors=np.zeros(len(mesh.faces), dtype=np.int32))
    np.savez_compressed(truth_root/'surface.npz', vertices_ros_m=mesh.vertices, sequence=15, source_time_s=1.)
    truth = dict(source_epoch='unit', sequence=15, source_time_s=1.,
        rotation_world_body=np.eye(3).tolist(), chassis_position_ros_m=[0.,0.,0.],
        rotation_world_optical=[[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]],
        camera_position_ros_m=[0.,0.,1.], surface_file='surface.npz',
        actors=[dict(name='actor', position_ros_m=[2.,0.,0.])])
    (truth_root/'truth_posthoc.jsonl').write_text(json.dumps(truth)+'\n')
    observation = dict(source_epoch='unit', sequence=15, source_time_s=1., frame_id='base_footprint',
        available=True, source_age_s=.05, observations=[dict(track_id=7, position_valid=True,
        position=[1.91,0.,1.], depth_m=1.91, anchor='visible_torso_surface')])
    stale = dict(observation, source_epoch='different_source_epoch')
    (tmp_path/'persons.jsonl').write_text(json.dumps(observation)+'\n'+json.dumps(stale)+'\n')
    result = evaluate(tmp_path, tmp_path/'evaluation')
    assert result['evaluated_positions'] == 1
    assert abs(result['actor_origin_xy_offset_m']['mean']-.09) < 1e-12
    assert abs(result['nearest_surface_distance_3d_m']['mean']-.01) < 1e-12
    assert abs(result['torso_anchor_ray_z_error_m']['mean']-.01) < 1e-12
    assert result['exclusions_and_failures']['exact_epoch_sequence_truth_missing'] == 1
    assert result['no_acceptance_threshold_invented'] is True
