"""The voltage-model current target cannot inherit a hardware-chop margin."""
import copy
import importlib.util
import json
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("hardware_budget", ROOT / "tools/hardware/budget.py")
budget = importlib.util.module_from_spec(spec)
spec.loader.exec_module(budget)


def test_candidate_target_cannot_borrow_hardware_chop_margin():
    parameters = json.loads((ROOT / "models/minisegway/v1_hardware/hardware_parameters.json").read_text())
    normal = budget.calculate(parameters)
    assert normal["all_screen_cases_pass"]
    assert normal["minimum_candidate_target_margin"] < normal["minimum_hardware_chop_estimate_margin"]

    reduced = copy.deepcopy(parameters)
    reduced["motor"]["continuous_current_design_bound_a"] = .25
    limited = budget.calculate(reduced)
    assert not limited["all_screen_cases_pass"]
    assert not any(row["pass_screen"] for row in limited["screen_cases"])
    assert limited["all_hardware_chop_estimate_screens_pass"]
    assert limited["HARDWARE_VERIFIED"] is False
