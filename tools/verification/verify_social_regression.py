"""Serial reuse of the existing build and frozen regressions for Social V1.

Run only after the Gate 0 batch and outside RGB-D/shadow resource windows.
No production code, test thresholds, motion authority or physics are changed.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[2]
PYTHON = ROOT / ".venv/bin/python"


def commands(phase: str, output: Path):
    py = str(PYTHON)
    tool = lambda name: str(ROOT / "tools/verification" / name)
    if phase == "build":
        return [("build_workspace", ["bash", "scripts/build_ros.sh"], 600)]
    if phase == "tests":
        return [
            ("pytest", [py, "-m", "pytest", "-q", "tests", "ros2_ws/src", "--junitxml=" + str(output / "pytest_junit.xml")], 600),
            ("colcon_test", [py, "-m", "colcon", "--log-base", str(output / "colcon_logs"),
                             "test", "--build-base", "ros2_ws/build", "--install-base", "ros2_ws/install",
                             "--executor", "sequential"], 600),
            ("colcon_test_result", [py, "-m", "colcon", "--log-base", str(output / "colcon_logs"),
                                    "test-result", "--test-result-base", "ros2_ws/build", "--verbose"], 120),
            ("spatial_protocol", [py, tool("verify_spatial_protocol.py"), "--output-dir", str(output / "spatial_protocol")], 180),
            ("mcu_revocation", [py, tool("verify_mcu_revocation.py"), "--output-dir", str(output / "mcu_revocation")], 60),
        ]
    if phase == "native":
        return [("native_" + suite, [py, tool("verify_cross_language.py"), "--backend", "native",
                                     "--suite", suite, "--output-dir", str(output / ("native_" + suite))], 600)
                for suite in ("baseline", "radial", "safety", "dynamic", "stream")]
    if phase == "physical":
        return [
            ("slam_integration", [py, tool("verify_slam_integration.py"), "--output-dir", str(output / "slam/mapping"),
                                  "--scenario", "mapping", "--duration", "82"], 240),
            ("slam_evaluation", [py, tool("evaluate_slam_map.py"), str(output / "slam/mapping")], 180),
            ("formal_navigation", [py, tool("verify_formal_navigation.py"), "--bindings",
                                   str(ROOT / "models/minisegway/retail_navigation/results/session_20261022/maps/bookstore_bindings.json"),
                                   "--output-dir", str(output / "formal_navigation"), "--domain-id", "94"], 240),
            ("pending_resume", [py, tool("verify_navigation_safety.py"), "--output-dir", str(output / "pending_resume"),
                                "--faults", "cancel_during_resume"], 180),
        ]
    raise ValueError(phase)


def source_hashes():
    paths = list((ROOT / "ros2_ws/src").rglob("*"))
    paths += list((ROOT / "tools/verification").glob("*.py"))
    paths += [ROOT / "scripts/build_ros.sh", ROOT / "scripts/env.sh",
              ROOT / "models/minisegway/mini_segway.xml",
              ROOT / "models/minisegway/slam_toolbox_integration/acceptance.json",
              ROOT / "models/minisegway/retail_navigation/acceptance.json"]
    suffixes = {".py", ".cpp", ".c", ".h", ".hpp", ".yaml", ".json", ".xml", ".sh", ".txt", ".msg"}
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(set(paths)) if p.is_file() and p.suffix in suffixes
            and "__pycache__" not in p.parts}


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--phase", choices=("build", "tests", "native", "physical"), required=True)
    cli.add_argument("--output-dir", type=Path, required=True)
    args = cli.parse_args()
    # sys.executable's spelling must stay in the project venv. resolve() alone
    # would also accept system Python through the venv's executable symlink.
    if Path(sys.executable).absolute() != PYTHON.absolute():
        raise SystemExit("Use the project .venv/bin/python, not system Python")
    out = args.output_dir.resolve()
    result_roots = [ROOT / "models/minisegway" / project / "results" for project in
                    ("social_navigation", "social_navigation_reliability", "spatial_runtime_integrity", "observable_encounter_v1")]
    if not any(out.is_relative_to(root) for root in result_roots):
        raise SystemExit("Results must remain inside this project's result directory")
    out.mkdir(parents=True, exist_ok=True)
    summary_file = out / (args.phase + "_summary.json")
    if summary_file.exists():
        raise SystemExit("Refuse overwriting prior evidence: " + str(summary_file))
    todo = commands(args.phase, out)
    if any((out / (label + ".txt")).exists() for label, _, _ in todo):
        raise SystemExit("Refuse overwriting existing command output")
    environment = os.environ.copy()
    environment.update(ROS_LOG_DIR=str(out / "ros_logs"), ROS_DOMAIN_ID="94")
    summary = {
        "phase": args.phase,
        "scope": "new serial host/software and original physical simulation regressions; no hardware/GUI",
        "python": sys.executable,
        "python_version": sys.version,
        "source_sha256": source_hashes(),
        "commands": [],
        "passed": False,
        "strict_whole_physics_safety_time_parity": {
            "status": "known_previous_fail_not_repeated",
            "limit_s": 2e-12,
            "prior_maximum_s": 3.4283687000424834e-12,
            "reason": "Social V1 does not change these semantics; no deadline/tolerance change or benchmark retuning"
        },
    }
    try:
        for label, argv, timeout in todo:
            entry = {"label": label, "argv": argv, "timeout_s": timeout, "started_host_s": time.monotonic()}
            summary["commands"].append(entry)
            print(json.dumps({"event": "start", "phase": args.phase, "label": label}), flush=True)
            with (out / (label + ".txt")).open("w") as log:
                proc = subprocess.Popen(argv, cwd=ROOT, env=environment, stdout=log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
                try:
                    entry["returncode"] = proc.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    entry["timeout"] = True
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        entry["returncode"] = proc.wait(timeout=20)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGTERM)
                        entry["returncode"] = proc.wait(timeout=10)
            entry["duration_s"] = time.monotonic() - entry["started_host_s"]
            entry["passed"] = entry["returncode"] == 0 and not entry.get("timeout", False)
            summary_file.write_text(json.dumps(summary, indent=2) + "\n")
            print(json.dumps({"event": "end", **entry}), flush=True)
        summary["passed"] = all(x["passed"] for x in summary["commands"])
    finally:
        summary_file.write_text(json.dumps(summary, indent=2) + "\n")
    if not summary["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
