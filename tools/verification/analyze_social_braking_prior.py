"""Post-hoc analysis of preserved native Bookstore braking traces.

This reads completed experiments only. It grants no motion qualification and
does not replay, publish or change controller/safety configuration.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_SOURCE = ROOT / "models/minisegway/native_runtime/results/session_20261023/regression/native_runtime_faults_v2"
CASES = ("STOP", "WAIT", "CANCEL", "command_expiry", "lease_expiry",
         "scan_health_loss", "localization_health_loss", "cancel_during_resume")


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def analyze_case(path: Path, output: Path) -> dict:
    files = {name: path / name for name in (
        "frozen_result_posthoc.json", "motion_authority.json", "fixture_ingress.json", "summary.json")}
    data = {name: json.loads(source.read_text()) for name, source in files.items()}
    history = data["frozen_result_posthoc.json"]["history_50hz"]
    safety = data["motion_authority.json"]["safety_events"]
    takeover = next(event for event in safety if event["event"] == "safety_takeover")
    start = float(takeover["time_s"])
    acquire = next(event for event in data["fixture_ingress.json"]
                   if event["command"] == "ACQUIRE" and event["accepted"] and event["time_s"] > start)
    end = float(acquire["time_s"])
    anchor = min(history, key=lambda row: abs(row["t"] - start))
    # Legacy traces accumulate double times; matching the nearest stored sample
    # is diagnostic alignment, never an epsilon in a production freshness gate.
    rows = [row for row in history if anchor["t"] <= row["t"] < end]
    if len(rows) < 2:
        raise ValueError(f"no_braking_interval:{path}")
    dt = sorted(b["t"] - a["t"] for a, b in zip(rows, rows[1:]))[len(rows) // 2 - 1]
    physical = lambda row: (row["p_GT_m"], row["lateral_GT_m"])
    x0, y0 = physical(anchor)
    displacement = lambda row: ((physical(row)[0] - x0)**2 + (physical(row)[1] - y0)**2)**.5
    path_length = sum(((physical(b)[0] - physical(a)[0])**2 +
                       (physical(b)[1] - physical(a)[1])**2)**.5
                      for a, b in zip(rows, rows[1:]))
    thresholds = {}
    for limit in (.03, .02):
        last_bad = max((i for i, row in enumerate(rows) if abs(row["v_GT_m_s"]) > limit), default=-1)
        index = last_bad + 1
        stable = rows[index] if index < len(rows) and rows[-1]["t"] - rows[index]["t"] >= .5 else None
        thresholds[str(limit)] = {
            "criterion": "absolute GT longitudinal speed remains at or below threshold through the last sample before explicit new ACQUIRE; at least 0.5s remaining",
            "first_stable_source_time_s": None if stable is None else stable["t"],
            "elapsed_after_takeover_s": None if stable is None else stable["t"] - start,
            "last_observed_violation_source_time_s": None if last_bad < 0 else rows[last_bad]["t"],
            "finite_observation_window_only": True,
        }
    held = next(event for event in safety if event["event"] == "safe_hold" and event["time_s"] >= start)
    reference_safety = next(row for row in rows if row["feedforward_phase"] == "SAFETY")
    record = {
        "case": path.name,
        "source_files": {name: {"path": str(source.relative_to(ROOT)), "sha256": sha(source)}
                         for name, source in files.items()},
        "original_case_passed": data["summary.json"]["passed"],
        "takeover_reason": takeover["reason"],
        "takeover_source_time_s": start,
        "takeover_issued_source_time_s": takeover["issued_time_s"],
        "next_explicit_acquire_source_time_s": end,
        "anchor_stored_time_s": anchor["t"],
        "anchor_alignment_difference_s": anchor["t"] - start,
        "sample_interval_s": dt,
        "samples": len(rows),
        "initial_GT_longitudinal_speed_m_s": anchor["v_GT_m_s"],
        "initial_reference_speed_m_s": anchor["v_ref_m_s"],
        "first_stored_safety_reference_time_s": reference_safety["t"],
        "first_stored_safety_reference_elapsed_s": reference_safety["t"] - start,
        "mcu_safe_hold_source_time_s": held["time_s"],
        "mcu_safe_hold_elapsed_s": held["time_s"] - start,
        "maximum_forward_excursion_m": max(row["p_GT_m"] - x0 for row in rows),
        "maximum_planar_displacement_m": max(map(displacement, rows)),
        "post_takeover_planar_path_length_m": path_length,
        "physical_settling": thresholds,
        "legacy_summary_braking_forward_distance_m": data["summary.json"]["braking_forward_distance_posthoc_m"],
        "scope": "prior single-direction fixed-fixture MuJoCo physical trace, shared C99 MCU and frozen LQR; no RGB-D/actual Nav2 Action load",
        "future_bound_or_hardware_certificate": False,
    }
    target = output / f"{path.name}_trace.csv"
    with target.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=("source_time_s", "GT_forward_m", "GT_lateral_m",
            "GT_speed_m_s", "reference_speed_m_s", "physical_planar_displacement_m", "feedforward_phase"))
        writer.writeheader()
        for row in rows:
            writer.writerow(dict(source_time_s=row["t"], GT_forward_m=row["p_GT_m"],
                GT_lateral_m=row["lateral_GT_m"], GT_speed_m_s=row["v_GT_m_s"],
                reference_speed_m_s=row["v_ref_m_s"], physical_planar_displacement_m=displacement(row),
                feedforward_phase=row["feedforward_phase"]))
    record["derived_trace"] = {"path": str(target.relative_to(ROOT)), "sha256": sha(target)}
    return record


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source-dir", type=Path, default=DEFAULT_SOURCE)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    summary = {
        "schema_version": 1,
        "analysis": "preserved_native_braking_posthoc",
        "diagnostic_only": True,
        "motion_qualification_granted": False,
        "script_sha256": sha(Path(__file__)),
        "interpreter": sys.executable,
        "python_version": sys.version,
        "GT_read_only_after_completed_prior_trials": True,
        "cases": [analyze_case(args.source_dir / case, output) for case in CASES],
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({"cases": len(summary["cases"]), "motion_qualification_granted": False,
        "summary": str(output / "summary.json")}))


if __name__ == "__main__":
    main()
