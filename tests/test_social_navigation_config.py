"""Composition invariants: one Nav2, unchanged frozen motion/sensor settings."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
import yaml

from companionbot_bringup.social_navigation import social_parameters

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "ros2_ws/src/companionbot_bringup/config"


def inputs():
    return (yaml.safe_load((CONFIG / "nav2.yaml").read_text()),
            yaml.safe_load((CONFIG / "social_layer.yaml").read_text()),
            CONFIG / "social_motion_qualification.json")


def test_baseline_is_original_and_shadow_changes_only_social_layer():
    baseline, policy, qualification = inputs()
    original = deepcopy(baseline)
    assert social_parameters(baseline, "BASELINE", policy, qualification) == original
    shadow = social_parameters(baseline, "SHADOW", policy, qualification)
    for name in ("local_costmap", "global_costmap"):
        costmap = shadow[name][name]["ros__parameters"]
        assert costmap["plugins"].pop() == "social_layer"
        social = costmap.pop("social_layer")
        assert social == {**policy, "shadow": True}
    assert shadow == original
    assert baseline == original


def test_current_motion_profile_fails_qualification():
    baseline, policy, qualification = inputs()
    with pytest.raises(ValueError, match="SOCIAL motion is unqualified"):
        social_parameters(baseline, "SOCIAL", policy, qualification)


def test_qualification_cannot_outlive_its_evidence(tmp_path):
    baseline, policy, _ = inputs()
    record = tmp_path / "qualification.json"
    evidence = tmp_path / "evidence.json"
    evidence.write_text(json.dumps({"passed": True}))
    record.write_text(json.dumps({"schema_version": 1, "social_motion_qualified": True,
        "gate0": {"path": str(evidence), "sha256": "old"},
        "perception": {"path": str(evidence), "sha256": "old"}}))
    with pytest.raises(ValueError, match="evidence changed"):
        social_parameters(baseline, "SOCIAL", policy, record)


def test_duplicate_plugin_is_rejected():
    baseline, policy, qualification = inputs()
    shadow = social_parameters(baseline, "SHADOW", policy, qualification)
    with pytest.raises(ValueError, match="one canonical"):
        social_parameters(shadow, "SHADOW", policy, qualification)
