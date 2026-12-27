"""One Lite design/check using the existing ZOH/DARE and sensorized C99 path.

No parameter search, baseline edit, physical qualification, arm or flashing.
"""
import argparse
import ctypes as C
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import closure_dynamics as old

ROOT=Path(__file__).resolve().parents[2]
PROJECT=ROOT/'models/minisegway/V1_Lite_Build_Release/cost_revision'


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir',type=Path,required=True)
    args=cli.parse_args();out=args.output_dir.resolve()
    if out.exists() or (PROJECT/'control.json').exists():
        cli.error('Preserve the single design/run: output and control.json must not already exist')
    out.mkdir(parents=True)
    p=json.loads((PROJECT/'hardware_parameters.json').read_text())
    frozen=json.loads((ROOT/'firmware/generated/frozen_config.json').read_text())
    control=old.synthesize(p,frozen)  # one reuse of original Q/R, ZOH and DARE
    limit=p['driver']['software_current_target_a']*p['motor']['wheel_torque_per_amp_estimate_nm_a']
    control.update(version='lite-a-nominal-r1',per_wheel_allocator_limit_nm=limit,
        voltage_model_current_target_a=p['driver']['software_current_target_a'],
        voltage_model_no_load_current_compensation_a=0.,
        hardware_parameters_sha256=old.digest(PROJECT/'hardware_parameters.json'),
        synthesis_count=1,parameter_correction_count=0,
        scope='Lite nominal mass budget and motor typicals; first protected hardware trial still required')
    old.dump(PROJECT/'control.json',control)
    spec=json.loads((old.D/'preregistration.json').read_text())
    spec.update(duration_s=8.,command_no_load_current_a=0.,
        software_current_target_a=p['driver']['software_current_target_a'],
        per_wheel_allocator_limit_nm=limit)
    spec['criteria']['continuous_motor_current_a']=.3
    # The existing runner's current screen is fixed at1.375A. Report our .3A
    # screen separately; do not claim the historical screen rates this motor.
    profile={'id':'lite_final_single_nominal','bus_v':7.4,'delay_ticks':1,
             'hard_trip_a':1.333333333,'inductance_h':.001}
    lib=old.get_voltage_library(out)
    bounded=lib.cb_voltage_model_bounded
    bounded.argtypes=[C.c_double]*11+[C.POINTER(C.c_double),C.POINTER(C.c_int)]
    bounded.restype=C.c_int
    def voltage(*args):
        return bounded(*args[:8],p['electrical']['bus_min_v'],p['electrical']['bus_max_v'],p['motor']['voltage_cap_v'],*args[8:])
    initial=float(np.rad2deg(control['nominal_pitch_rad']))+2.
    old.dump(out/'parameters_input.json',p)
    old.dump(out/'check_input.json',{'spec':spec,'profile':profile,'initial_absolute_pitch_deg':initial,
        'initial_perturbation_deg':2.,'payload_kg':0,'synthesis_count':1,'gain_search_count':0})
    result,trace,xml=old.run_case(p,spec,profile,0,initial,control['K'],SimpleNamespace(cb_voltage_model=voltage))
    np.savez_compressed(out/'trace.npz',trace=trace,columns=old.COLUMNS)
    (out/'model.xml').write_text(xml)
    per_side_rms=np.sqrt(np.mean(trace[:,11:13]**2,axis=0))
    bodymass,com,_=old.aggregate(p)
    old.dump(out/'summary.json',{'scope':'one8s nominal direction/balance feasibility; no physical test',
        'HARDWARE_VERIFIED':False,'synthesis_count':1,'gain_search_count':0,
        'physics_dt_s':.001,'control_dt_s':.002,'configuration_id':p['configuration_id'],
        'total_budget_mass_kg':sum(x['mass_kg'] for x in p['components']),
        'nonrotating_mass_kg':bodymass,'body_com_xyz_m':com.tolist(),
        'K':control['K'],'nominal_pitch_rad':control['nominal_pitch_rad'],
        'case':result,'per_side_rms_current_a':per_side_rms.tolist(),
        'continuous_current_screen_a':.3,'continuous_current_screen_pass':bool(np.max(per_side_rms)<=.3),
        'nominal_feasible':bool(result['pass_all'] and np.max(per_side_rms)<=.3),
        'controller_oracle_access':False,
        'limits':['Mass/CoM/motor R/Kt/Ke/L and friction are unmeasured budgets/typicals, not identification.',
          'MPU6050 nominal2ms delay model; actual DRDY/filter/IRQ timing and G474 WCET require commissioning.',
          'Voltage model and idealized current chopping exclude PWM ripple, gearbox backlash and battery transients.',
          'No claim of bearing lifetime, Pi-native timing, temperature or actual torque.',
          'Original failure thresholds kept; historical1.375A screen is superseded here by explicit per-side0.3A screen.'],
        'source_sha256':{str(x.relative_to(ROOT)):old.digest(x) for x in [PROJECT/'hardware_parameters.json',PROJECT/'control.json',Path(__file__),Path(old.__file__),ROOT/'firmware/boards/nucleo_g474re/board_math.c']}})
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
