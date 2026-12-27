"""Generate an explicit measured board calibration; never arms or flashes.

Default candidate header derives from the canonical hardware JSON and is
inhibited. A measured input may qualify sensors independently of the controller;
controller qualification requires the owner's real evidence path and gains.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CANONICAL = ROOT / "models/minisegway/v1_hardware/hardware_parameters.json"
CONTROL = ROOT / "models/minisegway/v1_hardware/design_closure/dynamics/campaign_r1_correction/hardware_control_r1.json"
DRIVER = ROOT / "models/minisegway/v1_hardware/design_closure/electrical/candidate_parameters.json"
DEFAULT = ROOT / "firmware/boards/nucleo_g474re/hardware_calibration.h"


def generate(measured=None):
    p = json.loads(CANONICAL.read_text())
    m = p["motor"]
    control = json.loads(CONTROL.read_text())
    driver = p["driver"]
    cfg = {
        "CALIBRATION_ACCEPTED": 0, "LQR_QUALIFIED": 0, "BENCH_QUALIFIED": 0,
        "WHEEL_RADIUS_M": p["geometry"]["wheel_radius_m"],
        "COUNTS_PER_REV": m["counts_per_output_rev"],
        "LEFT_SIGN": 1, "RIGHT_SIGN": 1, "MOTOR_LEFT_SIGN": 1, "MOTOR_RIGHT_SIGN": -1,
        "NOMINAL_PITCH": p["dynamics_experiment"]["nominal_pitch_rad"],
        "RESISTANCE_OHM": m["model_R_ohm"],
        "KT_WHEEL_NM_A": m["wheel_torque_per_amp_estimate_nm_a"],
        "KE_WHEEL_V_S_RAD": (m["voltage_nominal_v"]-m["no_load_current_a"]*m["model_R_ohm"])/(m["no_load_rpm"]*math.tau/60),
        "NO_LOAD_CURRENT_A": control["voltage_model_no_load_current_compensation_a"],
        "CURRENT_LIMIT_A": driver["software_current_target_a"],
        "SENSE_OFFSET_V": driver["current_sense_offset_v"],
        "SENSE_V_PER_A": driver["current_sense_v_per_a"],
        "ADC_REFERENCE_V": p["electrical"]["adc_reference_v_candidate"],
        "BUS_DIVIDER_RATIO": p["electrical"]["bus_divider_ratio"],
        "GYRO_BIAS_X": 0., "GYRO_BIAS_Y": 0., "GYRO_BIAS_Z": 0.,
    }
    gain = "{" + ", ".join(map(repr, control["K"])) + "}"  # existing identified hardware K; no synthesis
    if measured is not None:
        if measured.get("configuration_id") != p["configuration_id"]:
            raise ValueError("Calibration belongs to a different hardware configuration")
        values = measured["values"]
        if set(values) != set(cfg)-{"CALIBRATION_ACCEPTED", "LQR_QUALIFIED", "BENCH_QUALIFIED"}:
            raise ValueError("Provide every measured value; unknown/missing keys rejected")
        for key, value in values.items():
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"Nonfinite/non-numeric {key}")
        for key in ("LEFT_SIGN", "RIGHT_SIGN", "MOTOR_LEFT_SIGN", "MOTOR_RIGHT_SIGN"):
            if values[key] not in (-1, 1): raise ValueError(f"Invalid polarity {key}")
        if not .02 < values["WHEEL_RADIUS_M"] < .15 or not 100 < values["COUNTS_PER_REV"] < 100000:
            raise ValueError("Implausible wheel/encoder calibration")
        for key in ("RESISTANCE_OHM", "KT_WHEEL_NM_A", "KE_WHEEL_V_S_RAD", "CURRENT_LIMIT_A"):
            if values[key] <= 0: raise ValueError(f"Invalid positive coefficient {key}")
        if values["CURRENT_LIMIT_A"] > driver["software_current_target_a"]:
            raise ValueError("Calibration cannot increase the candidate continuous current limit")
        if not 0 <= values["NO_LOAD_CURRENT_A"] < values["CURRENT_LIMIT_A"]:
            raise ValueError("Invalid no-load current")
        if not 2.5 <= values["ADC_REFERENCE_V"] <= 3.6 or not 4.0 <= values["BUS_DIVIDER_RATIO"] <= 10.0:
            raise ValueError("Invalid measured ADC reference or bus divider ratio")
        for flag, evidence in (("CALIBRATION_ACCEPTED", "sensor_evidence"), ("LQR_QUALIFIED", "controller_evidence"), ("BENCH_QUALIFIED", "bench_evidence")):
            accepted = measured.get(flag.lower(), False)
            if type(accepted) is not bool: raise ValueError("Qualification must be a boolean")
            if accepted:
                proof = ROOT / measured[evidence]
                if not proof.is_file(): raise ValueError(f"Missing physical qualification evidence: {proof}")
                cfg[flag] = 1
        if cfg["LQR_QUALIFIED"]:
            if not cfg["CALIBRATION_ACCEPTED"]: raise ValueError("Controller requires accepted sensor calibration")
            gains = measured.get("lqr_gain", control["K"])
            if gains != control["K"]: raise ValueError("Use the frozen hardware K; new synthesis is outside this release")
            if len(gains) != 4 or not all(isinstance(x, (int,float)) and math.isfinite(x) for x in gains):
                raise ValueError("Four finite identified LQR gains required")
            gain = "{" + ", ".join(map(repr, gains)) + "}"
        if not 0 <= values["SENSE_OFFSET_V"] < .1 or not .9 < values["SENSE_V_PER_A"] < 1.3:
            raise ValueError("Invalid DRV8874 IPROPI calibration")
        cfg.update(values)
    lines = ["/* Generated by tools/embedded/configure_hardware.py; do not edit.",
             " * Candidate coefficients are estimates until physical evidence is accepted. */",
             "#ifndef CB_HARDWARE_CALIBRATION_H", "#define CB_HARDWARE_CALIBRATION_H",
             '#define CB_HW_SOURCE_SHA256 "' + hashlib.sha256(CANONICAL.read_bytes()).hexdigest() + '"']
    lines += ["/* Hardware K source SHA256: " + hashlib.sha256(CONTROL.read_bytes()).hexdigest() + " */",
              "/* Driver parameters derive from CB_HW_SOURCE_SHA256 canonical driver section. */"]
    lines += [f"#define CB_HW_{key} {value!r}" for key,value in cfg.items()]
    lines += ["#define CB_HW_LQR_GAIN " + gain, "#endif", ""]
    return "\n".join(lines)


def generate_lite(parameters, control_path, measured=None, local_operator=False):
    """The same board/estimator/core with explicit purchased Lite boundaries."""
    parameters=Path(parameters); control_path=Path(control_path)
    p=json.loads(parameters.read_text()); control=json.loads(control_path.read_text())
    m=p['motor']; d=p['driver']; e=p['electrical']; g=p['geometry']
    if p.get('profile')!='v1_lite' or d.get('backend')!='drv8833' or p['imu'].get('backend')!='mpu6050':
        raise ValueError('Lite build requires explicit MPU6050/DRV8833 purchased profile')
    cfg={
        'IMU_MPU6050':1, 'DRIVER_DRV8833':1,
        'WHEEL_RADIUS_M':g['wheel_radius_m'], 'COUNTS_PER_REV':m['counts_per_output_rev'],
        'LEFT_SIGN':1, 'RIGHT_SIGN':1, 'MOTOR_LEFT_SIGN':1, 'MOTOR_RIGHT_SIGN':-1,
        'NOMINAL_PITCH':control.get('nominal_pitch_rad',0.),
        'RESISTANCE_OHM':m['model_R_ohm'],
        'KT_WHEEL_NM_A':m['wheel_torque_per_amp_estimate_nm_a'],
        'KE_WHEEL_V_S_RAD':(m['voltage_nominal_v']-m['no_load_current_a']*m['model_R_ohm'])/(m['no_load_rpm']*math.tau/60),
        'NO_LOAD_CURRENT_A':0., 'CURRENT_LIMIT_A':d['software_current_target_a'],
        'ADC_REFERENCE_V':e.get('adc_reference_v_candidate',3.3),
        'BUS_DIVIDER_RATIO':e.get('bus_divider_ratio',6.),
        'BUS_MIN_V':e['bus_min_v'], 'BUS_MAX_V':e['bus_max_v'],
        'MOTOR_VOLTAGE_CAP_V':m['voltage_cap_v'],
        'WHEEL_LIMIT_NM':control['per_wheel_allocator_limit_nm'],
        'IMU_FILTER_DELAY_S':.002,
        'GYRO_BIAS_X':0., 'GYRO_BIAS_Y':0., 'GYRO_BIAS_Z':0.,
    }
    flags={'CALIBRATION_ACCEPTED':0,'LQR_QUALIFIED':0,'BENCH_QUALIFIED':0}
    if measured is not None:
        selected_id=p['configuration_id']+('-local-buttons' if local_operator else '')
        if measured.get('configuration_id')!=selected_id:
            raise ValueError('Calibration belongs to a different Lite hardware configuration')
        values=measured['values']
        if set(values)!=set(cfg): raise ValueError('Every Lite numeric value must be supplied; no extra keys')
        for key,value in values.items():
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
                raise ValueError('Nonfinite/non-numeric '+key)
        for key in ('IMU_MPU6050','DRIVER_DRV8833'):
            if values[key]!=1: raise ValueError('Cannot change purchased backend in calibration')
        for key in ('LEFT_SIGN','RIGHT_SIGN','MOTOR_LEFT_SIGN','MOTOR_RIGHT_SIGN'):
            if values[key] not in (-1,1): raise ValueError('Invalid polarity '+key)
        if not .02<values['WHEEL_RADIUS_M']<.06 or not 100<values['COUNTS_PER_REV']<100000:
            raise ValueError('Implausible Lite wheel/encoder scale')
        if not 0<values['CURRENT_LIMIT_A']<=d['software_current_target_a']:
            raise ValueError('Cannot increase selected motor software current target')
        if not 6.0<=values['BUS_MIN_V']<values['BUS_MAX_V']<=9.0 or not 0<values['MOTOR_VOLTAGE_CAP_V']<=8.4:
            raise ValueError('Lite power bounds must stay inside the selected2S hardware')
        if values['WHEEL_LIMIT_NM']!=cfg['WHEEL_LIMIT_NM'] or not .001<=values['IMU_FILTER_DELAY_S']<=.004:
            raise ValueError('Gain/allocator identity or physical filter delay mismatch')
        for key in ('RESISTANCE_OHM','KT_WHEEL_NM_A','KE_WHEEL_V_S_RAD'):
            if values[key]<=0: raise ValueError('Invalid motor coefficient '+key)
        if not 0<=values['NO_LOAD_CURRENT_A']<values['CURRENT_LIMIT_A'] or not 2.5<=values['ADC_REFERENCE_V']<=3.6 or not 4<=values['BUS_DIVIDER_RATIO']<=10:
            raise ValueError('Invalid current/ADC calibration')
        for flag,evidence in (('CALIBRATION_ACCEPTED','sensor_evidence'),('LQR_QUALIFIED','controller_evidence'),('BENCH_QUALIFIED','bench_evidence')):
            accepted=measured.get(flag.lower(),False)
            if type(accepted) is not bool: raise ValueError('Qualification must be boolean')
            if accepted:
                proof=ROOT/measured[evidence]
                if not proof.is_file(): raise ValueError('Missing commissioning evidence '+str(proof))
                flags[flag]=1
        if flags['LQR_QUALIFIED'] and not flags['CALIBRATION_ACCEPTED']:
            raise ValueError('Controller requires accepted sensor calibration')
        if measured.get('lqr_gain',control['K'])!=control['K']:
            raise ValueError('Do not replace the once-designed Lite gain in a calibration file')
        cfg.update(values)
    lines=['/* Generated by configure_hardware.py --parameters; default DISARMED. */',
        '#ifndef CB_HARDWARE_CALIBRATION_H','#define CB_HARDWARE_CALIBRATION_H',
        '#define CB_HW_SOURCE_SHA256 '+json.dumps(hashlib.sha256(parameters.read_bytes()).hexdigest()),
        '#define CB_HW_CONFIGURATION_ID '+json.dumps(p['configuration_id']+('-local-buttons' if local_operator else '')),
        '#define CB_HW_DRIVER_ID "baud-dance-drv8833"','#define CB_HW_IMU_ID "gy521-mpu6050"',
        '#define CB_HW_LOCAL_OPERATOR '+str(int(local_operator)),
        '#define CB_HW_OPERATOR_ID '+json.dumps('local-buttons' if local_operator else 'uart'),
        '/* Lite K source SHA256: '+hashlib.sha256(control_path.read_bytes()).hexdigest()+' */']
    lines += [f'#define CB_HW_{key} {value!r}' for key,value in (flags|cfg).items()]
    lines += ['#define CB_HW_LQR_GAIN {'+', '.join(map(repr,control['K']))+'}', '#endif','']
    return '\n'.join(lines)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--input", type=Path)
    cli.add_argument("--parameters", type=Path, help="Explicit Lite canonical JSON; legacy default is unchanged")
    cli.add_argument("--control", type=Path, help="Once-designed Lite control JSON required with --parameters")
    cli.add_argument("--local-operator", action="store_true", help="Plan B only: compile an explicit local-button source, never UART fallback")
    cli.add_argument("--output", type=Path)
    cli.add_argument("--check-default", action="store_true")
    cli.add_argument("--template", action="store_true", help="Write a complete inhibited measured-input template to --output")
    args = cli.parse_args()
    if bool(args.parameters)!=bool(args.control): cli.error('--parameters and --control must be used together')
    if args.local_operator and not args.parameters: cli.error('--local-operator requires the explicit Lite parameters/control')
    selected=lambda data=None: generate_lite(args.parameters,args.control,data,args.local_operator) if args.parameters else generate(data)
    if args.template:
        if not args.output: cli.error("--template requires --output")
        values = {}
        for line in selected().splitlines():
            if line.startswith("#define CB_HW_"):
                key, value = line[len("#define CB_HW_"):].split(" ", 1)
                if key not in {"CALIBRATION_ACCEPTED", "LQR_QUALIFIED", "BENCH_QUALIFIED", "LQR_GAIN", "SOURCE_SHA256", "CONFIGURATION_ID", "DRIVER_ID", "IMU_ID", "LOCAL_OPERATOR", "OPERATOR_ID"}: values[key] = json.loads(value)
        selected_id=json.loads((args.parameters or CANONICAL).read_text())["configuration_id"]+('-local-buttons' if args.local_operator else '')
        args.output.write_text(json.dumps({"configuration_id": selected_id, "calibration_accepted": False, "lqr_qualified": False, "bench_qualified": False, "values": values}, indent=2)+"\n")
    elif args.check_default:
        if DEFAULT.read_text() != generate(): raise SystemExit("Candidate header differs from canonical hardware JSON")
        print("Candidate board calibration matches canonical hardware JSON; output remains inhibited")
    else:
        text = selected(json.loads(args.input.read_text()) if args.input else None)
        if args.parameters and not args.output: cli.error('Lite header requires independent --output; never overwrite legacy default')
        dest = args.output or DEFAULT
        dest.parent.mkdir(parents=True, exist_ok=True); dest.write_text(text)
        print(f"Generated {dest}; local physical arm remains mandatory")


if __name__ == "__main__":
    main()
