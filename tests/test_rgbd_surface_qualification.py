"""Analytic adversarial labels for the offline one-way truth evaluator."""
import numpy as np
import trimesh

from tools.verification.qualify_rgbd_surfaces import (
    actor_scene_time, label_pixels, nearest_skin, overlaps,
)
from tools.verification.qualify_rgbd_timeliness import consumer_facts, costmap_facts


def test_occluder_background_invalid_and_hidden_surface_stay_distinct():
    measured = np.array([2., 4., 1., 3., np.nan, 9., 2.])
    skin = np.array([2., np.inf, 2., 2., 2., 2., 2.])
    actor = np.array([0, -1, 0, 0, 0, 0, 1])
    labels, people = label_pixels(measured, skin, actor)
    assert labels.tolist() == [1, 2, 3, 4, 0, 0, 1]
    assert people == {0: 1, 1: 1}


def test_closest_person_is_selected_before_hidden_actor_not_by_origin():
    far = trimesh.creation.box(extents=[1., 1., .2])
    far.apply_translation([0., 0., 3.])
    near = trimesh.creation.box(extents=[.5, .5, .2])
    near.apply_translation([0., 0., 2.])
    z, person = nearest_skin([far, near], np.zeros(3), np.eye(3), np.eye(3), [[0., 0.]])
    assert person.tolist() == [1]
    assert np.allclose(z, [1.9])


def test_source_scene_update_preserves_16ms_quantization_and_overlap_gate():
    assert actor_scene_time(.002) == 0.
    assert actor_scene_time(1.876) == 1.872
    assert actor_scene_time(30.00000000001) == 30.
    assert overlaps([0., 0., 10., 10.], [5., 0., 15., 10.])
    assert not overlaps([0., 0., 10., 10.], [8., 0., 18., 10.])


def test_timeliness_counts_source_identity_once_and_preserves_end_censoring():
    row = dict(consumer_valid=True, source_epoch='a', sequence=4, source_time_s=2.,
        arrival_host_s=12.1, consumer_host_age_s=.1, consumer_source_age_s=.1,
        observations=[dict(track_id=1, position_valid=True)])
    facts = consumer_facts([row, dict(row)], 10.)
    assert facts['valid_position_frames'] == 1
    assert facts['longest_observed_no_valid_position_interval_s'] == 8.
    assert facts['any_person_no_valid_position_intervals_including_censored_boundaries'][-1]['censored'] == 'right_end_of_observation'


def test_costmap_status_never_guesses_source_epoch_or_planner_read(tmp_path):
    import json
    status = dict(reason='fresh_surface', sequence='4', host_age_s='.15',
        arrival_host_s=12.15, surface_count='1', mode='SHADOW')
    (tmp_path/'global_status.jsonl').write_text(json.dumps(status)+'\n')
    person = dict(consumer_valid=True, source_epoch='a', sequence=4,
        observations=[dict(track_id=1, position_valid=True)])
    result = costmap_facts(tmp_path, [person, dict(person, source_epoch='b')])
    assert result['global']['actual_fresh_surface_cycles'] == 1
    assert result['global']['actual_witnesses'] == []
    assert result['global']['unlinked']['no_unique_epoch_for_status_sequence'] == 1
    assert result['global']['planner_read_age_s'] is None


def test_timeliness_never_subtracts_source_times_across_epoch_reset():
    def row(epoch, sequence, source):
        return dict(consumer_valid=True, source_epoch=epoch, sequence=sequence,
            source_time_s=source, arrival_host_s=12.1, consumer_host_age_s=.1,
            consumer_source_age_s=.1,
            observations=[dict(track_id=1, position_valid=True)])
    facts = consumer_facts([row('old', 4, 8.), row('new', 1, .1)], 10.)
    assert len(facts['per_epoch_track']) == 2
    assert facts['any_person_source_inter_valid_gap_s']['count'] == 0
    assert facts['longest_observed_no_valid_position_interval_s'] is None
    assert facts['interruption_epoch_scope'].startswith('unavailable:')


def test_timeliness_zero_valid_positions_preserves_full_censored_window():
    facts = consumer_facts([], 10.)
    assert facts['valid_position_frames'] == 0
    assert facts['longest_observed_no_valid_position_interval_s'] == 10.
    assert facts['any_person_no_valid_position_intervals_including_censored_boundaries'][0]['censored'] == 'both_startup_and_end'
