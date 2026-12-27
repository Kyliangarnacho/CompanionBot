"""Bounded hardware-budget experiment. Sensorized C estimator, unchanged frozen K.

Not a hardware controller, calibration or acceptance. Model is generated from the
procurement mass budget; motor electrical dynamics and uncertain inertias are
explicit limits. All oracle pose access is restricted to post-hoc evaluation.
"""
from __future__ import annotations
import argparse
import ctypes as C
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
from companionbot_control.runtime import native as n

ROOT = Path(__file__).resolve().parents[2]

def make_model(body_mass, com_height, inertia, radius, track, wheel_mass, payload, nominal_pitch):
    # Original plant coordinate convention: +X wheel axis, -Y forward, +Z up.
    # Canonical inertias are ROS forward/left/up: model axes are left/back/up.
    # Swap Ixx/Iyy when expressing diagonal budget inertia in model axes.
    root = ET.Element('mujoco', model='V1 procurement budget, NOT frozen baseline')
    ET.SubElement(root,'option',timestep='0.001',integrator='implicitfast',gravity='0 0 -9.81')
    world=ET.SubElement(root,'worldbody')
    ET.SubElement(world,'geom',name='floor',type='plane',size='5 5 .1',friction='1 .005 .0001')
    body=ET.SubElement(world,'body',name='chassis',pos=f'0 0 {radius-.0001}')
    ET.SubElement(body,'freejoint')
    ET.SubElement(body,'inertial',mass=str(body_mass),pos=f'0 {np.tan(nominal_pitch)*com_height} {com_height}',diaginertia=' '.join(map(str,[inertia[1],inertia[0],inertia[2]])))
    ET.SubElement(body,'geom',type='box',pos='0 0 .11',size='.105 .09 .08',contype='0',conaffinity='0')
    ET.SubElement(body,'site',name='imu',pos='0 0 .02',size='.002')
    if payload:
        p=ET.SubElement(body,'body',name='payload',pos='0 0 .30')
        ET.SubElement(p,'geom',type='box',size='.06 .06 .04',mass=str(payload),contype='0',conaffinity='0')
    for sign,label in [(-1,'left'),(1,'right')]:
        w=ET.SubElement(body,'body',name=label,pos=f'{sign*track/2} 0 0')
        ET.SubElement(w,'joint',name=label,type='hinge',axis='1 0 0',damping='.002',frictionloss='.002')
        ET.SubElement(w,'geom',type='cylinder',size=f'{radius} .005',quat='.7071067812 0 .7071067812 0',mass=str(wheel_mass),friction='1 .005 .0001')
    actuator=ET.SubElement(root,'actuator')
    for label in ['left','right']:
        ET.SubElement(actuator,'motor',joint=label,gear='1',ctrllimited='true',ctrlrange='-.63 .63')
    sensors=ET.SubElement(root,'sensor')
    ET.SubElement(sensors,'accelerometer',site='imu')
    ET.SubElement(sensors,'gyro',site='imu')
    for label in ['left','right']: ET.SubElement(sensors,'jointpos',joint=label)
    return ET.tostring(root,encoding='unicode')

def run(xml, pitch_deg, gain, radius, counts_per_rev, nominal_pitch):
    model=mujoco.MjModel.from_xml_string(xml); data=mujoco.MjData(model)
    angle=np.deg2rad(pitch_deg)
    data.qpos[3:7]=[np.cos(angle/2),np.sin(angle/2),0,0]
    mujoco.mj_forward(model,data)
    lib=n.library(); state=C.create_string_buffer(lib.cb_estimator_size()); estimate=n.Estimate()
    cfg=n.EstimatorConfig(.002,.5,80.,counts_per_rev,radius,.05,.25,1,1,1,1)
    n.checked(lib.cb_estimator_init(state,C.byref(cfg)))
    rows=[]; clips=0; peak=0.; fell=False
    for tick in range(1000):
        # Simulator physics produces accelerometer/gyro/relative encoder sensor data.
        # No pose, velocity, payload truth or post-hoc theta_eq enters estimator/control.
        sd=data.sensordata.copy()
        counts=np.rint(sd[6:8]*counts_per_rev/(2*np.pi)).astype(np.int64)
        sample=n.Sensor(n.D3(*sd[:3]),n.D3(*sd[3:6]),0.,(C.c_int64*2)(*counts),0)
        fn=lib.cb_estimator_reset if tick==0 else lib.cb_estimator_update
        n.checked(fn(state,C.byref(sample),C.byref(estimate)))
        request=n.feedback(gain,[estimate.position,estimate.velocity,estimate.theta-nominal_pitch,estimate.theta_dot])
        torque=float(np.clip(request/2,-.63,.63)); clips+=abs(request)>1.26
        data.ctrl[:]=torque
        for _ in range(2): mujoco.mj_step(model,data)
        # Independent evaluator may read pose for fall/trajectory evidence only.
        truth_pitch=float(np.arctan2(data.xmat[1].reshape(3,3)[2,1],data.xmat[1].reshape(3,3)[2,2]))
        peak=max(peak,abs(truth_pitch)); fell |= abs(truth_pitch)>np.pi/4
        rows.append([data.time,estimate.position,estimate.velocity,estimate.theta,request,torque,truth_pitch,float(-data.qpos[1])])
    return {'initial_pitch_deg':pitch_deg,'duration_s':float(data.time),'finite':bool(np.isfinite(rows).all()),
            'fell':fell,'peak_pitch_deg':float(np.rad2deg(peak)),'saturated_ticks':clips,
            'final_position_m_posthoc':float(-data.qpos[1]),'controller_oracle_access':False},np.array(rows)

def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--parameters',type=Path,required=True)
    cli.add_argument('--output-dir',type=Path,required=True)
    a=cli.parse_args(); p=json.loads(a.parameters.read_text()); out=a.output_dir.resolve()
    out.mkdir(parents=True,exist_ok=True)
    if (out/'summary.json').exists(): raise SystemExit('Refuse to overwrite experiment')
    # Explicit model input schema, independent of changing BOM table presentation.
    q=p['dynamics_experiment']
    (out/'parameters_input.json').write_text(json.dumps(p,indent=2)+'\n')
    f=ROOT/'firmware/generated/frozen_config.json'; frozen=json.loads(f.read_text())
    summary={'scope':'budget-derived geometry, ideal wheel torque; not hardware acceptance','K':frozen['K_id'],
             'frozen_config_sha256':hashlib.sha256(f.read_bytes()).hexdigest(),
             'parameters_sha256':hashlib.sha256(a.parameters.read_bytes()).hexdigest(),
             'inertia_axis_mapping':'ROS Iyy -> model Ixx; ROS Ixx -> model Iyy; Izz unchanged',
             'physics_dt_s':.001,'control_dt_s':.002,'nominal_pitch_rad':q['nominal_pitch_rad'],
             'per_wheel_limit_nm':.63,'hardware_verified':False,'cases':[],
             'limits':['Approximate mass-budget inertia; no gearbox backlash, electrical lag, slip uncertainty or battery dynamics.',
                       'Ideal torque actuator is optimistic; voltage-PWM real actuator has no calibrated torque guarantee.',
                       'No gain search; no controller payload truth; no conclusion about actual stability.']}
    for payload in [0.,1.]:
        xml=make_model(q['body_mass_kg'],q['body_com_height_above_axle_m'],q['body_diaginertia_kg_m2'],q['wheel_radius_m'],q['track_width_m'],q['single_wheel_rotating_mass_kg'],payload,q['nominal_pitch_rad'])
        (out/f'model_payload_{payload:g}.xml').write_text(xml)
        for pitch in [0.,2.,5.]:
            result,trace=run(xml,pitch,frozen['K_id'],q['wheel_radius_m'],q['counts_per_output_rev'],q['nominal_pitch_rad'])
            result['payload_kg']=payload; summary['cases'].append(result)
            np.savez_compressed(out/f'trace_payload_{payload:g}_pitch_{pitch:g}.npz',trace=trace,
                                columns=['time','p_est','v_est','theta_est','sum_requested_nm','wheel_ideal_nm','pitch_posthoc','p_posthoc'])
    summary['all_finite']=all(c['finite'] for c in summary['cases'])
    summary['no_fall_all_cases']=all(not c['fell'] for c in summary['cases'])
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n'); print(json.dumps(summary,indent=2))

if __name__=='__main__': main()
