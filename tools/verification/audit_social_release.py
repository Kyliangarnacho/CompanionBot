"""Read-only frozen-source and installed-artifact audit for Social V1."""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parents[2]
NATIVE = ROOT / "models/minisegway/native_runtime/results/session_20261023"
RGBD = ROOT / "models/minisegway/rgbd_foundation/results/session_20261026"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", required=True, type=Path)
    cli.add_argument("--source-only", action="store_true")
    args = cli.parse_args()
    output = args.output.resolve()
    if output.exists():
        raise SystemExit("Refuse overwriting evidence: " + str(output))
    result_roots = [ROOT / "models/minisegway" / project / "results" for project in
                    ("social_navigation", "social_navigation_reliability", "spatial_runtime_integrity", "observable_encounter_v1")]
    if not any(output.is_relative_to(root) for root in result_roots):
        raise SystemExit("Output must remain in this engineering session")
    prior_native = json.loads((NATIVE / "source_snapshot_before.json").read_text())["files"]
    prior_rgbd = json.loads((RGBD / "source_snapshot_before.json").read_text())["files"]
    plan = json.loads((RGBD / "native_baseline/regression_plan.json").read_text())["source_sha256"]
    frozen = {p: expected for p, expected in prior_native.items()
              if any(p.startswith("models/minisegway/stage" + n + "/") for n in ("3", "4", "5", "6"))}
    protected = {p: expected for p, expected in prior_rgbd.items()
                 if p.startswith("ros2_ws/src/companionbot_control/native/") or p.startswith("firmware/")}
    protected.update(plan)
    for p in ("ros2_ws/src/companionbot_bringup/config/nav2.yaml",
              "ros2_ws/src/companionbot_bringup/config/nav2_geometry.json"):
        protected[p] = prior_rgbd[p]
    def check_set(expected):
        records = {p: {"expected_sha256": digest, "actual_sha256": sha(ROOT / p)}
                   for p, digest in expected.items()}
        changed = [p for p, item in records.items() if item["expected_sha256"] != item["actual_sha256"]]
        return {"count": len(records), "unchanged": len(records)-len(changed), "changed_or_missing": changed,
                "files": records, "passed": not changed}
    checks = {}
    details = {"frozen_stage3_to_6": check_set(frozen), "protected_runtime_inputs": check_set(protected)}
    checks["frozen_stage3_to_6_unchanged"] = details["frozen_stage3_to_6"]["passed"]
    checks["protected_runtime_inputs_unchanged"] = details["protected_runtime_inputs"]["passed"]
    binding_path = ROOT / "models/minisegway/retail_navigation/results/session_20261022/maps/bookstore_bindings.json"
    binding = json.loads(binding_path.read_text())
    checks["canonical_map_version"] = binding["map_version"] == "b48c61b3b2bf76d5"
    # The canonical loader validates map image, catalog, destination and proof
    # hashes. The source-only audit checks the directly declared files here.
    details["map_files"] = {}
    for key, digest_key in (("map_yaml", "map_sha256"), ("catalog_source", "catalog_sha256"),
                            ("destination_config", "destination_config_sha256"),
                            ("reachability_evidence", "reachability_evidence_sha256")):
        p = Path(binding[key])
        actual = sha(p)
        details["map_files"][key] = {"path": str(p), "expected_sha256": binding[digest_key], "actual_sha256": actual}
        checks["map_" + key] = actual == binding[digest_key]
    packages = sorted(ET.parse(p).getroot().findtext("name") for p in (ROOT / "ros2_ws/src").glob("*/package.xml"))
    details["packages"] = packages
    checks["eight_original_plus_one_social_package"] = len(packages) == 9 and "companionbot_social_navigation" in packages
    if not args.source_only:
        from companionbot_contracts.navigation_map import load_map_binding
        loaded = load_map_binding(binding_path)
        checks["canonical_loader_validates_map_and_dependencies"] = loaded["map_version"] == binding["map_version"]
        details["python_modules"] = {}
        for name in ("companionbot_perception.ros.rgbd_detector", "companionbot_simulation.core.rgbd_scene",
                     "companionbot_simulation.runtime.rgbd", "companionbot_simulation.ros.rgbd_source"):
            spec = importlib.util.find_spec(name)
            installed = Path(spec.origin) if spec is not None and spec.origin else Path("/unavailable")
            source = ROOT / "ros2_ws/src" / name.split(".")[0] / Path(*name.split(".")).with_suffix(".py")
            details["python_modules"][name] = {"source": str(source), "loaded": str(installed),
                                                "source_sha256": sha(source), "loaded_sha256": sha(installed)}
            checks["installed_python_" + name] = sha(source) is not None and sha(source) == sha(installed)
        details["installed_sources"] = {}
        pairs = []
        for p in (ROOT / "ros2_ws/src/companionbot_bringup/launch").glob("*.launch.py"):
            pairs.append((p, ROOT / "ros2_ws/install/companionbot_bringup/share/companionbot_bringup/launch" / p.name))
        for p in (ROOT / "ros2_ws/src/companionbot_interfaces/msg").glob("Person*.msg"):
            pairs.append((p, ROOT / "ros2_ws/install/companionbot_interfaces/share/companionbot_interfaces/msg" / p.name))
        p = ROOT / "ros2_ws/src/companionbot_social_navigation/social_layer.xml"
        pairs.append((p, ROOT / "ros2_ws/install/companionbot_social_navigation/share/companionbot_social_navigation/social_layer.xml"))
        for name in ("social_layer.yaml", "social_motion_qualification.json"):
            pairs.append((ROOT / "ros2_ws/src/companionbot_bringup/config" / name,
                          ROOT / "ros2_ws/install/companionbot_bringup/share/companionbot_bringup/config" / name))
        for source, installed in pairs:
            name = str(source.relative_to(ROOT))
            details["installed_sources"][name] = {"source_sha256": sha(source), "installed": str(installed),
                                                    "installed_sha256": sha(installed)}
            checks["installed_source_" + name] = sha(source) is not None and sha(source) == sha(installed)
        details["native_artifacts"] = {}
        for name, p in {
            "spatial_state": ROOT / "ros2_ws/install/companionbot_control/lib/companionbot_control/spatial_state",
            "mcu_core": ROOT / "ros2_ws/install/companionbot_control/lib/libcompanionbot_core.so",
            "social_layer": ROOT / "ros2_ws/install/companionbot_social_navigation/lib/libcompanionbot_social_layer.so",
            "person_observation": ROOT / "ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation",
            "person_observation_recorder": ROOT / "ros2_ws/install/companionbot_perception/lib/companionbot_perception/person_observation_recorder",
        }.items():
            digest = sha(p)
            details["native_artifacts"][name] = {"installed": str(p), "resolved": str(p.resolve()), "sha256": digest}
            checks["native_artifact_" + name] = digest is not None
        for name in ("companionbot_follow._native_runtime", "companionbot_simulation._native_simulation"):
            spec = importlib.util.find_spec(name)
            p = Path(spec.origin) if spec is not None and spec.origin else Path("/unavailable")
            digest = sha(p)
            details["native_artifacts"][name] = {"loaded": str(p), "sha256": digest}
            checks["native_artifact_" + name] = digest is not None
        details["upstream_versions"] = {name: ET.parse(Path("/opt/ros/jazzy/share") / name / "package.xml").getroot().findtext("version")
                                       for name in ("nav2_costmap_2d", "nav2_smac_planner", "nav2_regulated_pure_pursuit_controller", "slam_toolbox")}
    result = {"scope": "read-only source protection" if args.source_only else "read-only source/install release audit",
              "python": sys.executable, "checks": checks, "details": details, "passed": all(checks.values())}
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"passed": result["passed"], "checks": checks,
                      "frozen_files": len(frozen), "protected_inputs": len(protected)}), flush=True)
    if not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
