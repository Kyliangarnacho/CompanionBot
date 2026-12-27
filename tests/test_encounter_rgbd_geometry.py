"""Independent counterexamples for the single offline connectivity candidate."""
import numpy as np

from tools.verification.audit_rgbd_roi import sample
from tools.verification.encounter_rgbd_geometry import component_candidate


CONFIG = dict(roi=[.30, .70, .20, .65], seed_normalized_in_roi=[[.5,.3],[.35,.3],[.65,.3]],
              neighbour_axial_depth_max_delta_m=.04, connectivity=4,
              minimum_samples=12, minimum_valid_fraction=.65,
              minimum_component_fraction_of_valid=.65)


def test_curved_depth_gradient_without_global_median_support():
    depth = np.tile(np.linspace(1., 2., 100, dtype=np.float32), (200, 1))
    baseline, _, _ = sample(depth, [0, 0, 99, 199], CONFIG['roi'])
    candidate, pixels, selected = component_candidate(depth, [0,0,99,199], CONFIG)
    assert not baseline['valid']
    assert candidate['valid']
    u, v = candidate['pixel']
    assert candidate['median_m'] == depth[v, u]
    assert np.any(np.all(pixels[selected] == [u,v], axis=1))


def test_disconnected_depth_seeds_are_not_arbitrarily_assigned():
    depth = np.ones((200,100), dtype=np.float32)
    depth[:, 50:] = 3.
    candidate, _, _ = component_candidate(depth, [0,0,99,199], CONFIG)
    assert not candidate['valid']
    assert candidate['reason'] == 'inconsistent_depth_seeds'


def test_no_valid_depth_cannot_supply_surface():
    depth = np.full((200,100), np.nan, dtype=np.float32)
    candidate, _, selected = component_candidate(depth, [0,0,99,199], CONFIG)
    assert not candidate['valid']
    assert candidate['reason'] == 'insufficient_valid_depth'
    assert not selected.any()


def test_consistent_background_plane_cannot_be_semantically_certified_by_geometry():
    # This is a known limitation, not a promotion test: a detector misbox on a
    # background plane passes connectivity. Only independent labels reject it.
    depth = np.full((200,100), 7., dtype=np.float32)
    candidate, _, _ = component_candidate(depth, [0,0,99,199], CONFIG)
    assert candidate['valid']
    assert candidate['median_m'] == 7.
