"""Verify release evidence and source preservation; never qualify real hardware.

This is an offline artifact audit, not a second robot entry point. A successful
audit can (and currently must) accompany a HOLD engineering decision.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
V1 = ROOT / "models/minisegway/v1_hardware"
CLOSURE = V1 / "design_closure"
# Only current documents, disposition metadata, and its derived source hash may
# change. The archived documents and all existing experiments remain immutable.
ALLOWED_CHANGES = {
    "CURRENT_STATE.md", "docs/HARDWARE_V1.md",
    "firmware/boards/nucleo_g474re/hardware_calibration.h",
    "firmware/boards/nucleo_g474re/MDK-ARM/companionbot_g474.uvprojx",
    *(f"models/minisegway/v1_hardware/{name}" for name in (
        "BOM.csv", "hardware_parameters.json", "qualification.json",
        "final_report.md", "learning_log.md", "hardware_design.md",
        "upstream_decisions.md", "VALIDATION_PLAN.md", "RELEASE_CHECKLIST.md",
    )),
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def strict_json(path):
    def reject(value):
        raise ValueError(f"Non-JSON numeric constant {value} in {path}")
    return json.loads(path.read_text(), parse_constant=reject)


def verify():
    failures = []
    before = strict_json(CLOSURE / "audit/before_manifest.json")
    changed, missing = [], []
    for relative, expected in before.items():
        path = ROOT / relative
        if not path.is_file():
            missing.append(relative)
        elif sha(path) != expected:
            changed.append(relative)
    unexpected = sorted(set(changed) - ALLOWED_CHANGES)
    if missing or unexpected:
        failures.append("Pre-existing source/evidence changed outside reviewed allowlist")

    json_count = 0
    for path in CLOSURE.rglob("*.json"):
        strict_json(path)
        json_count += 1
    qualification = strict_json(V1 / "qualification.json")
    parameters = strict_json(V1 / "hardware_parameters.json")
    if qualification["HARDWARE_VERIFIED"] is not False or parameters["status"]["HARDWARE_VERIFIED"] is not False:
        failures.append("Physical verification cannot be claimed by this offline campaign")
    if qualification["procurement_release"] != "HOLD" or qualification["DESIGN_READY"] is not False:
        failures.append("Unclosed design must remain HOLD")
    with (V1 / "BOM.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    ids = [r["id"] for r in rows]
    if len(ids) != len(set(ids)):
        failures.append("Duplicate canonical BOM identifiers")
    if not rows or any(r.get("procurement_release") != "HOLD" for r in rows):
        failures.append("Every canonical BOM row must carry the assembly procurement hold")
    for row in rows:
        if int(row["quantity"]) < 0 or float(row["unit_price_usd"]) < 0:
            failures.append("Invalid BOM quantity or historical budget price")

    broken_links = []
    docs = [V1 / name for name in (
        "final_report.md", "learning_log.md", "hardware_design.md",
        "upstream_decisions.md", "VALIDATION_PLAN.md", "RELEASE_CHECKLIST.md")]
    docs += [ROOT / "CURRENT_STATE.md", ROOT / "docs/HARDWARE_V1.md"]
    for path in docs:
        for target in re.findall(r"\]\(([^)]+)\)", path.read_text()):
            if "://" in target or target.startswith("#"):
                continue
            local = target.split("#", 1)[0].strip("<>")
            if local and not (path.parent / local).exists():
                broken_links.append({"document": str(path.relative_to(ROOT)), "target": target})
    if broken_links:
        failures.append("Broken local delivery links")

    suffixes = (".dxf", ".step", ".scad", ".csv", ".json", ".npz", ".xml", ".kicad_sch")
    artifacts = [p for p in CLOSURE.rglob("*") if p.is_file() and p.suffix in suffixes
                 and "audit" not in p.relative_to(CLOSURE).parts]
    for directory in ("dynamics", "mechanical", "electrical"):
        if not (CLOSURE / directory / "audit.md").is_file():
            failures.append(f"Missing {directory} assessment")
    if not any(p.suffix == ".step" for p in artifacts) or not any(p.suffix == ".dxf" for p in artifacts):
        failures.append("No solid/CAM mechanical deliverables")
    return {
        "scope": "Offline artifact/source audit; PASS does not mean DESIGN_READY",
        "audit_passed": not failures,
        "engineering_decision": qualification["procurement_release"],
        "HARDWARE_VERIFIED": False,
        "baseline_files_checked": len(before),
        "baseline_files_unchanged": len(before) - len(changed) - len(missing),
        "reviewed_changed_paths": sorted(changed),
        "unexpected_changes": unexpected, "missing_baseline_files": missing,
        "strict_json_files_checked": json_count,
        "canonical_bom_rows": len(rows), "broken_links": broken_links,
        "artifacts": [{"path": str(p.relative_to(ROOT)), "sha256": sha(p)} for p in sorted(artifacts)],
        "failures": failures,
    }


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, default=CLOSURE / "audit/final_artifact_verification.json")
    args = cli.parse_args()
    result = verify()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "artifacts"}, indent=2))
    if not result["audit_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
