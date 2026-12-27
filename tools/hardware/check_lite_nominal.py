"""One conditional Lite nominal check using existing C99/plant diagnostic code.

Not a controller release, supplier rating, identification or motion permission.
Never writes the frozen plant, gains, board header or hardware parameters.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

import closure_dynamics as existing

ROOT = Path(__file__).resolve().parents[2]
RELEASE = ROOT / "models/minisegway/V1_Lite_Build_Release"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    out = args.output_dir.resolve()
    if out.exists():
        parser.error("Choose a new session; preserve success and failure evidence")
    out.mkdir(parents=True)
    mechanical = RELEASE / "mechanical/candidate_parameters.json"
    parameters = json.loads(mechanical.read_text())
    # Datasheet typical values, used ONLY for this conditional DC model. Stall
    # extrapolation is not a continuous torque/current guarantee.
    parameters["motor"] = {
        "model": "DFRobot FIT0186 GB37Y3530-12V-251R",
        "voltage_nominal_v": 12.0,
        "no_load_rpm": 251.0,
        "no_load_current_a": .350,
        "model_R_ohm": 12.0 / 7.0,
        "wheel_torque_per_amp_estimate_nm_a": 18 * .0980665 / 7.0,
        "counts_per_output_rev": 16 * 4 * 43.8,
        "encoder_count_basis": "hypothesis:16 single-channel cycles per motor rev,x4; exact gearbox ratio/count needs actual one-turn capture",
        "source": "https://www.dfrobot.com.cn/goods-701.html",
        "all_electrical_coefficients_unidentified": True,
        "continuous_current_rating_a": None,
    }
    parameters["dynamics_experiment"] = {
        "single_wheel_rotating_mass_kg": sum(x["mass_kg"] for x in parameters["components"] if x["rotating"]) / 2,
        "nominal_pitch_rad": 0.0,
    }
    old = ROOT / "models/minisegway/v1_hardware/design_closure/dynamics"
    control_path = old / "campaign_r1_correction/hardware_control_r1.json"
    control = json.loads(control_path.read_text())
    spec = copy.deepcopy(json.loads((old / "preregistration.json").read_text()))
    spec.update(duration_s=8, command_no_load_current_a=0.0, software_current_target_a=1.1)
    # 7A is a hypothetical ideal clip at the motor's advertised stall current,
    # NOT DRI0041 current regulation (that module has no such regulator).
    profile = {"id": "lite_single_nominal_assumed", "bus_v": 12.0, "hard_trip_a": 7.0}
    existing.dump(out / "parameters_input.json", parameters)
    existing.dump(out / "check_input.json", dict(spec=spec, profile=profile, K=control["K"], initial_pitch_deg=2, payload_kg=0))
    result, trace, xml = existing.run_case(parameters, spec, profile, 0, 2, control["K"], existing.get_voltage_library(out))
    (out / "model.xml").write_text(xml)
    np.savez_compressed(out / "trace.npz", trace=trace, columns=existing.COLUMNS)
    mass, com, inertia = existing.aggregate(parameters)
    A, B, _ = existing.linear_model(parameters)
    poles = np.linalg.eigvals(A - B @ np.array(control["K"])[None, :])
    sources = [mechanical, control_path, Path(__file__), Path(existing.__file__), ROOT / "firmware/boards/nucleo_g474re/board_math.c"]
    existing.dump(out / "summary.json", {
        "scope": "one8s nominal assumption check; NOT hardware certification",
        "python": sys.executable, "HARDWARE_VERIFIED": False, "PURCHASE_READY": False,
        "controller_oracle_access": False, "synthesis_count": 0, "parameter_search_count": 0,
        "physics_dt_s": .001, "control_dt_s": .002, "K": control["K"],
        "nonrotating_mass_kg": mass, "com_above_axle_m": com.tolist(), "inertia_ros_kg_m2": inertia.tolist(),
        "linear_direction": "C99 returns -K*x; positive forward pitch must command wheels toward fall",
        "continuous_poles": [[float(x.real), float(x.imag)] for x in poles],
        "case": result,
        "limits": [
            "Candidate dimensions/mass/CoM/wheel SKU unverified; simplified floor/contact geometry inherited from old diagnostic.",
            "R/Kt/Ke inferred from typical stall/no-load; motor inductance1mH assumed, rotor inertia/backlash unmeasured.",
            "DRI0041 not implemented by old DRV8874 HAL; numerical signed-voltage model does not certify PWM/opto interface.",
            "1.1A software target is not actual current control or thermal protection; no supplier continuous-current rating.",
            "7A hypothetical ideal clip is not module hardware protection; battery/BMS/regen absent from model.",
            "Original pass_all/settling bands retained for comparison only; old thermal screen1.375A is NOT a FIT0186 rating.",
            "No new K or retry authorized by this result; incomplete hardware interfaces remain procurement blockers."
        ],
        "sources": [{"path": str(p.relative_to(ROOT)), "sha256": hashlib.sha256(p.read_bytes()).hexdigest()} for p in sources],
    })
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
