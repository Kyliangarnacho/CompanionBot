"""Offline qualification guard checks; no claim of physical calibration."""
import importlib.util
import json
from pathlib import Path
import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("hardware_config", ROOT / "tools/embedded/configure_hardware.py")
config = importlib.util.module_from_spec(spec)
spec.loader.exec_module(config)


def candidate():
    text = config.generate()
    values = {}
    for line in text.splitlines():
        if not line.startswith("#define CB_HW_"): continue
        key, value = line[len("#define CB_HW_"):].split(" ", 1)
        if key in ("CALIBRATION_ACCEPTED", "LQR_QUALIFIED", "SOURCE_SHA256", "LQR_GAIN", "BENCH_QUALIFIED"): continue
        values[key] = float(value)
    return {"configuration_id": json.loads(config.CANONICAL.read_text())["configuration_id"], "values": values}


def test_default_inhibited_and_canonical():
    text = config.generate()
    assert "#define CB_HW_CALIBRATION_ACCEPTED 0" in text
    assert "#define CB_HW_LQR_QUALIFIED 0" in text
    assert config.DEFAULT.read_text() == text


@pytest.mark.parametrize("key,value", [("LEFT_SIGN",0), ("KT_WHEEL_NM_A",-1), ("CURRENT_LIMIT_A",5), ("GYRO_BIAS_X",float("nan")), ("ADC_REFERENCE_V",5), ("BUS_DIVIDER_RATIO",0)])
def test_bad_calibration_rejects(key,value):
    data=candidate();data["values"][key]=value
    with pytest.raises(ValueError):config.generate(data)


def test_qualification_requires_evidence(tmp_path):
    data=candidate();data["calibration_accepted"]=True;data["sensor_evidence"]=str(tmp_path / "missing.json")
    with pytest.raises(ValueError):config.generate(data)


def test_sensor_qualification_does_not_arm_controller(tmp_path):
    evidence=tmp_path / "host_fixture_only.json";evidence.write_text(json.dumps({"scope":"fixture"}))
    data=candidate();data.update(calibration_accepted=True,sensor_evidence=str(evidence))
    text=config.generate(data)
    assert "#define CB_HW_CALIBRATION_ACCEPTED 1" in text
    assert "#define CB_HW_LQR_QUALIFIED 0" in text
