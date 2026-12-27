#!/usr/bin/env python3
"""Reproducible procurement/dynamics budget; never a qualification or arm token."""
from __future__ import annotations
import argparse,csv,hashlib,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]

def calculate(p):
    body=[x for x in p['components'] if not x['rotating']]
    mb=sum(x['mass_kg'] for x in body);mt=sum(x['mass_kg'] for x in p['components'])
    com=[sum(x['mass_kg']*x['center_xyz_m'][j] for x in body)/mb for j in range(3)]
    inertia=[]
    for i in range(3):
        j,k=[a for a in range(3) if a!=i]
        inertia.append(sum(x['mass_kg']*((x['envelope_xyz_m'][j]**2+x['envelope_xyz_m'][k]**2)/12+(x['center_xyz_m'][j]-com[j])**2+(x['center_xyz_m'][k]-com[k])**2) for x in body))
    r=p['geometry']['wheel_radius_m'];motor=p['motor'];kt=motor['wheel_torque_per_amp_estimate_nm_a'];i0=motor['no_load_current_a']
    omega=motor['no_load_rpm']*2*math.pi/60
    ke=(motor['voltage_nominal_v']-motor['model_R_ohm']*i0)/omega
    # Keep the unqualified hardware chop hypothesis separate from the current
    # target used by the candidate firmware voltage model. Neither is measured
    # wheel torque, a current controller or a manufacturer continuous rating.
    hardware_chop_assumption_a=3.0
    candidate_current_target_a=motor['continuous_current_design_bound_a']
    cases=[]
    for payload in (0,.25,1):
        mass=mt+payload;h=(mb*com[2]+payload*p['payload']['center_xyz_m'][2])/(mb+payload)
        for tilt in (0,2,5):
            accel=.5;roll=.03
            traction=mass*(accel+roll*9.80665)*r/2
            gravity=(mb+payload)*9.80665*h*math.sin(math.radians(tilt))/2
            required=traction+gravity
            for speed in (.0,.4,.6):
                i=max(0,(p['power']['arm_voltage_min_v']-ke*speed/r)/motor['model_R_ohm'])
                hardware_available=min(.63,max(0,kt*(min(i,hardware_chop_assumption_a)-i0)))
                candidate_available=min(.63,max(0,kt*(min(i,candidate_current_target_a)-i0)))
                cases.append(dict(payload_kg=payload,tilt_deg=tilt,speed_m_s=speed,acceleration_m_s2=accel,rolling_coefficient=roll,per_wheel_screen_nm=required,hardware_chop_estimate_available_nm=hardware_available,hardware_chop_estimate_margin=hardware_available/required,hardware_chop_estimate_pass=hardware_available>=required,candidate_target_estimate_available_nm=candidate_available,margin=candidate_available/required,required_estimated_current_a=required/kt+i0,pass_screen=candidate_available>=required))
    power=p['power'];logic_w=power['low_voltage_load_budget_w'];logic_battery=logic_w/power['converter_efficiency_conservative']/power['arm_voltage_min_v']
    # Main and auxiliary relay coil budget is on12V, outside the5V converter load.
    coil_power_budget_w=2.5;coil_current=coil_power_budget_w/power['arm_voltage_min_v']
    selected={'motor_left','motor_right','battery','dc_converter','pi5_and_cooler','nucleo_g474re','lsm6dsox_breakout','d435_and_mount','rplidar_a1','drivers_and_shunt','contactors_estop_fuses'}
    devices=[x for x in p['components'] if x['name'] in selected];intersections=[]
    for ai,a in enumerate(devices):
        for b in devices[ai+1:]:
            over=[(a['envelope_xyz_m'][j]+b['envelope_xyz_m'][j])/2-abs(a['center_xyz_m'][j]-b['center_xyz_m'][j]) for j in range(3)]
            if min(over)>1e-9:intersections.append(dict(a=a['name'],b=b['name'],overlap_m=over))
    e=p['dynamics_experiment']
    matches=abs(e['body_mass_kg']-mb)<1e-10 and all(abs(a-b)<1e-10 for a,b in zip(e['body_com_xyz_m'],com)) and all(abs(a-b)<1e-10 for a,b in zip(e['body_diaginertia_kg_m2'],inertia)) and e['counts_per_output_rev']==motor['counts_per_output_rev'] and e['wheel_radius_m']==r and abs(e['nominal_pitch_rad']+math.atan2(com[0],com[2]))<1e-12
    return dict(configuration_id=p['configuration_id'],budget_only=True,HARDWARE_VERIFIED=False,body_mass_kg=mb,total_mass_unloaded_kg=mt,body_com_xyz_m=com,body_diaginertia_box_budget_kg_m2=inertia,canonical_derived_parameters_match=matches,loaded_025kg_com_z_m=(mb*com[2]+.25*p['payload']['center_xyz_m'][2])/(mb+.25),no_load_speed_m_s=omega*r,encoder_distance_per_count_m=2*math.pi*r/motor['counts_per_output_rev'],encoder_counts_per_2ms_at04m_s=.4*.002/(2*math.pi*r/motor['counts_per_output_rev']),provisional_continuous_torque_screen_nm=kt*(candidate_current_target_a-i0),continuous_torque_is_manufacturer_rating=False,hardware_chop_design_assumption_a=hardware_chop_assumption_a,candidate_voltage_model_current_target_a=candidate_current_target_a,torque_screen_semantics='Uncalibrated steady voltage-model estimates; pass_screen and margin use the candidate firmware current target, never the separate hardware chop hypothesis. Neither estimate guarantees actual current or torque.',screen_case_count=len(cases),screen_cases=cases,all_screen_cases_pass=all(x['pass_screen'] for x in cases),all_hardware_chop_estimate_screens_pass=all(x['hardware_chop_estimate_pass'] for x in cases),minimum_candidate_target_margin=min(x['margin'] for x in cases),minimum_hardware_chop_estimate_margin=min(x['hardware_chop_estimate_margin'] for x in cases),logic_battery_current_budget_a=logic_battery,relay_coil_budget_w=coil_power_budget_w,relay_coil_current_budget_a=coil_current,dual_stall_plus_logic_and_coils_a=2*motor['stall_current_extrapolated_a']+logic_battery+coil_current,dual_3a_chop_plus_logic_and_coils_a=2*hardware_chop_assumption_a+logic_battery+coil_current,battery_continuous_limit_a=power['battery_continuous_a'],battery_stall_continuous_margin_a=power['battery_continuous_a']-(2*motor['stall_current_extrapolated_a']+logic_battery+coil_current),logic_converter_heat_budget_w=logic_w*(1/power['converter_efficiency_conservative']-1),battery_runtime_80pct_energy_at_60w_h=.8*power['battery_nominal_v']*power['battery_capacity_ah']/60,braking_translation_energy_at06m_s_j=.5*(mt+.25)*.6**2,primary_envelope_collisions=intersections,primary_device_pairs_checked=len(devices)*(len(devices)-1)//2,full_cad_interference_checked=False,underside_clearance_upright_m=r-.023,underside_clearance_pitch5deg_m=r-(.023*math.cos(math.radians(5))+.140*math.sin(math.radians(5))),procurement_blockers=['motor/output shaft radial-load rating and wheel load rating missing','connector cavity/crimp drawings and full mechanical mounting drawing unreleased','low-current G2 chopping tolerance not guaranteed','Pi GPIO overvoltage/transient protection not designed; USB total load unverified','braking clamp pulse energy and disconnect response unverified','SLP power-off low state and relay weld/dropout not qualified'])

def main():
    a=argparse.ArgumentParser(description=__doc__);a.add_argument('--parameters',type=Path,default=ROOT/'models/minisegway/v1_hardware/hardware_parameters.json');a.add_argument('--output',type=Path,default=ROOT/'models/minisegway/v1_hardware/results/budget.json');o=a.parse_args();raw=o.parameters.read_bytes();d=calculate(json.loads(raw));d['parameters_sha256']=hashlib.sha256(raw).hexdigest()
    bom=ROOT/'models/minisegway/v1_hardware/BOM.csv';rows=list(csv.DictReader(bom.open()));d['bom_sha256']=hashlib.sha256(bom.read_bytes()).hexdigest();d['bom_row_count']=len(rows);d['bom_robot_budget_usd']=round(sum(int(r['quantity'])*float(r['unit_price_usd']) for r in rows if not r['id'].startswith('T')),2);d['bom_tool_budget_usd']=round(sum(int(r['quantity'])*float(r['unit_price_usd']) for r in rows if r['id'].startswith('T')),2);d['bom_price_limit']='Mixed observed prices and explicit estimates; excludes tax/shipping/import; not a procurement release.'
    o.output.parent.mkdir(parents=True,exist_ok=True);o.output.write_text(json.dumps(d,indent=2)+'\n');print(json.dumps({k:d[k] for k in ('body_mass_kg','total_mass_unloaded_kg','canonical_derived_parameters_match','screen_case_count','all_screen_cases_pass','battery_stall_continuous_margin_a','primary_envelope_collisions','bom_robot_budget_usd')},indent=2))
    if not d['canonical_derived_parameters_match'] or d['primary_envelope_collisions']:raise SystemExit('Budget consistency/envelope check failed; review actual geometry.')
if __name__=='__main__':main()
