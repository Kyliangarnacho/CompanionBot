#!/usr/bin/env python3
"""Offline bounded V1 plant experiment; never arms, calibrates or qualifies hardware.

Uses the production C99 sensor estimator, feedback, yaw, allocator and board
voltage model. Simulator truth is used only by the physical motor and evaluator.
All output is append-only in the requested new session directory.
"""
from __future__ import annotations
import argparse
import ctypes as C
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import scipy
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete
from companionbot_control.runtime import native as n

ROOT=Path(__file__).resolve().parents[2]
PROJECT=ROOT/'models/minisegway/v1_hardware'
D=PROJECT/'design_closure/dynamics'
ROT=np.array([[0,1,0],[-1,0,0],[0,0,1.]]) # ROS forward/left/up -> model wheel-axis/rear/up

def digest(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,x): Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def fmt(x): return ' '.join(f'{v:.17g}' for v in np.ravel(x))

def aggregate(parameters):
    parts=[x for x in parameters['components'] if not x['rotating']]
    mass=sum(x['mass_kg'] for x in parts)
    com=sum(x['mass_kg']*np.array(x['center_xyz_m']) for x in parts)/mass
    inertia=np.zeros((3,3))
    for x in parts:
        m=x['mass_kg']; lengths=np.array(x['envelope_xyz_m']); delta=np.array(x['center_xyz_m'])-com
        inertia+=np.diag(m*(sum(lengths**2)-lengths**2)/12)+m*((delta@delta)*np.eye(3)-np.outer(delta,delta))
    return mass,com,inertia

def constants(p):
    m=p['motor'];ke=(12-m['model_R_ohm']*m['no_load_current_a'])/(m['no_load_rpm']*2*np.pi/60)
    return dict(R=m['model_R_ohm'],Kt=m['wheel_torque_per_amp_estimate_nm_a'],Ke=ke,I0=m['no_load_current_a'],eta=m['wheel_torque_per_amp_estimate_nm_a']/ke)

def make_model(p,profile,payload):
    mb,com,I=aggregate(p); c=constants(p)
    mb*=profile.get('mass_scale',1); com*=profile.get('height_scale',1)
    I*=profile.get('inertia_scale',1)
    pos=ROT@com; tensor=ROT@I@ROT.T
    radius=p['geometry']['wheel_radius_m'];track=p['geometry']['track_width_m'];wm=p['dynamics_experiment']['single_wheel_rotating_mass_kg'];mu=profile.get('friction',1.)
    root=ET.Element('mujoco',model='V1 balance design closure: budget, NOT measured hardware')
    ET.SubElement(root,'option',timestep='.001',integrator='implicitfast',gravity='0 0 -9.81')
    world=ET.SubElement(root,'worldbody')
    ET.SubElement(world,'geom',name='floor',type='plane',size='10 10 .1',friction=f'{mu} .005 .0001')
    body=ET.SubElement(world,'body',name='chassis',pos=f'0 0 {radius-.0001}')
    ET.SubElement(body,'freejoint')
    ET.SubElement(body,'inertial',mass=str(mb),pos=fmt(pos),fullinertia=fmt([tensor[0,0],tensor[1,1],tensor[2,2],tensor[0,1],tensor[0,2],tensor[1,2]]))
    ET.SubElement(body,'geom',type='box',pos='0 0 .11',size='.095 .14 .08',contype='0',conaffinity='0')
    base=p.get('diagnostic_base_contact',{})
    ET.SubElement(body,'geom',name='base_contact',type='box',pos=fmt(base.get('position_model_m',[0,0,-.0215])),size=fmt(base.get('half_size_model_m',[.095,.14,.0015])),friction=f'{mu} .005 .0001')
    ET.SubElement(body,'site',name='imu',pos=fmt(p.get('diagnostic_imu_position_model_m',[0,0,.02])),size='.002')
    if payload:
        pp=np.array(p['payload']['center_xyz_m']); pp[0]=profile.get('payload_x_m',0.)
        b=ET.SubElement(body,'body',name='payload',pos=fmt(ROT@pp))
        ET.SubElement(b,'geom',type='box',size='.06 .06 .04',mass=str(payload),contype='0',conaffinity='0')
    eta=profile.get('efficiency',c['eta']); kt=c['Kt']*eta/c['eta']
    for sign,name in [(-1,'left'),(1,'right')]:
        b=ET.SubElement(body,'body',name=name,pos=f'{sign*track/2} 0 0')
        ET.SubElement(b,'joint',name=name,type='hinge',axis='1 0 0',damping='.002',frictionloss=str(kt*c['I0']),armature=str(profile.get('armature',0.)))
        ET.SubElement(b,'geom',name=f'wheel_{name}',type='cylinder',size=f'{radius} .005',quat='.7071067811865476 0 .7071067811865476 0',mass=str(wm),friction=f'{mu} .005 .0001')
    acts=ET.SubElement(root,'actuator')
    # A physical current/voltage motor model below determines torque; no ideal
    # actuator clip hides a current/voltage violation. C99 allocator still .63Nm.
    for name in ['left','right']: ET.SubElement(acts,'motor',joint=name,gear='1')
    sensors=ET.SubElement(root,'sensor')
    ET.SubElement(sensors,'accelerometer',site='imu');ET.SubElement(sensors,'gyro',site='imu')
    for name in ['left','right']: ET.SubElement(sensors,'jointpos',joint=name)
    return ET.tostring(root,encoding='unicode')

def linear_model(p):
    mb,com,I=aggregate(p);h=np.hypot(com[0],com[2]);r=p['geometry']['wheel_radius_m'];mw=p['dynamics_experiment']['single_wheel_rotating_mass_kg'];iw=.5*mw*r*r
    M=np.array([[mb+2*mw+2*iw/r**2,mb*h],[mb*h,I[1,1]+mb*h*h]])
    A=np.zeros((4,4));A[0,1]=A[2,3]=1;A[[1,3],2]=np.linalg.solve(M,[0,mb*9.81*h])
    B=np.zeros((4,1));B[[1,3],0]=np.linalg.solve(M,[1/r,-1])
    return A,B,M

def synthesize(p,frozen):
    A,B,M=linear_model(p);cfg=json.loads((ROOT/'models/minisegway/lqr_baseline_config.json').read_text())
    Q=np.diag(cfg['Q_diag']);R=np.array([[cfg['R']]])
    ad,bd,_,_,_=cont2discrete((A,B,np.eye(4),np.zeros((4,1))),.002,method='zoh')
    P=solve_discrete_are(ad,bd,Q,R);K=np.linalg.solve(R+bd.T@P@bd,bd.T@P@ad)
    residual=ad.T@P@ad-P-ad.T@P@bd@K+Q
    eig=np.linalg.eigvals(ad-bd@K)
    # Independent mass-matrix projection from compiled MuJoCo model at nominal
    # pitch: wheel absolute roll=p/r, relative roll=p/r-theta.
    model=mujoco.MjModel.from_xml_string(make_model(p,{},0));d=mujoco.MjData(model)
    theta=p['dynamics_experiment']['nominal_pitch_rad'];d.qpos[3:7]=[np.cos(theta/2),np.sin(theta/2),0,0];mujoco.mj_forward(model,d)
    mass=np.zeros((model.nv,model.nv));mujoco.mj_fullM(model,mass,d.qM)
    J=np.zeros((8,2));J[1,0]=-1;J[3,1]=1;J[6:,0]=1/p['geometry']['wheel_radius_m'];J[6:,1]=-1
    projected=J.T@mass@J
    return dict(version='v1-hardware-lqr-r1',deployment_enabled=False,HARDWARE_VERIFIED=False,synthesis_count=1,parameter_correction_count=0,
        state=['p_m','v_m_s','theta_minus_nominal_rad','theta_dot_rad_s'],input='sum wheel torque Nm; cb_feedback returns -K*x',
        K=K[0].tolist(),frozen_K=frozen['K_id'],nominal_pitch_rad=theta,Q_diag=cfg['Q_diag'],R=cfg['R'],
        physics_dt_s=.001,control_dt_s=.002,per_wheel_allocator_limit_nm=.63,voltage_model_current_target_a=1.375,
        A=A.tolist(),B=B.tolist(),Ad=ad.tolist(),Bd=bd.tolist(),M_planar=M.tolist(),M_projected_mujoco=projected.tolist(),
        mass_matrix_max_abs_error=float(abs(M-projected).max()),dare_residual_norm=float(np.linalg.norm(residual)),
        closed_loop_poles=[[x.real,x.imag] for x in eig],frozen_K_continuous_poles=[[x.real,x.imag] for x in np.linalg.eigvals(A-B@np.array(frozen['K_id'])[None,:])],
        scope='Offline conditional feasibility candidate; no physical calibration, no firmware production selection.')

def historical_audit():
    hist=PROJECT/'results/dynamics_corrected_axes';cases=[]
    for path in sorted(hist.glob('trace*.npz')):
        z=np.load(path);x=z['trace'];fall=np.flatnonzero(abs(x[:,6])>np.pi/4)
        cases.append(dict(file=str(path.relative_to(ROOT)),sha256=digest(path),shape=list(x.shape),columns=z['columns'].tolist(),finite=bool(np.isfinite(x).all()),first_fall_s=float(x[fall[0],0]) if len(fall) else None,
            first_estimated_pitch_rad=float(x[0,3]),initial_true_pitch_rad=float(x[0,6]),peak_request_before_fall_nm=float(abs(x[:fall[0]+1,4]).max()) if len(fall) else float(abs(x[:,4]).max()),max_estimate_truth_pitch_error_before_fall_rad=float(abs(x[:fall[0]+1,3]-x[:fall[0]+1,6]).max()) if len(fall) else None))
    return dict(files=[dict(path=str(x.relative_to(ROOT)),bytes=x.stat().st_size,sha256=digest(x)) for x in sorted(hist.iterdir()) if x.is_file()],cases=cases)

def get_voltage_library(out):
    target=out/'libboard_voltage.so'
    subprocess.run(['cc','-std=c99','-shared','-fPIC','-O2',str(ROOT/'firmware/boards/nucleo_g474re/board_math.c'),'-o',str(target),'-lm'],check=True)
    lib=C.CDLL(str(target));lib.cb_voltage_model.argtypes=[C.c_double]*8+[C.POINTER(C.c_double),C.POINTER(C.c_int)];lib.cb_voltage_model.restype=C.c_int
    return lib

def run_case(p,spec,profile,payload,pitch,gain,voltage_lib):
    xml=make_model(p,profile,payload);model=mujoco.MjModel.from_xml_string(xml);data=mujoco.MjData(model)
    ang=np.deg2rad(pitch);data.qpos[3:7]=[np.cos(ang/2),np.sin(ang/2),0,0];mujoco.mj_forward(model,data)
    lib=n.library();state=C.create_string_buffer(lib.cb_estimator_size());est=n.Estimate();counts_rev=p['motor']['counts_per_output_rev'];r=p['geometry']['wheel_radius_m'];nom=p['dynamics_experiment']['nominal_pitch_rad'];c=constants(p)
    n.checked(lib.cb_estimator_init(state,C.byref(n.EstimatorConfig(.002,.5,80,counts_rev,r,.05,.25,1,1,1,1))))
    bus=profile.get('bus_v',12.8);R=c['R']*profile.get('R_scale',1);ke=c['Ke']*profile.get('Ke_scale',1);kt=c['Kt']*profile.get('efficiency',c['eta'])/c['eta'];L=profile.get('inductance_h',.001);hard=profile.get('hard_trip_a',30.)
    current=np.zeros(2);queue=[];delay=profile.get('delay_ticks',0);rng=np.random.default_rng(spec['seed']);rows=[];consecutive=0;max_consecutive=0;fall=False;gate=False; yawstate=n.YawEstimatorState();yawout=n.D3();pdctrl=n.NativeYawPD(.55,.2);base_hit=False
    for tick in range(round(spec['duration_s']/.002)):
        # Simulator produces sensors; only this array crosses controller boundary.
        sd=data.sensordata.copy();sd[:3]+=rng.normal(0,profile.get('accel_sigma',0),3);sd[3:6]+=rng.normal(0,profile.get('gyro_sigma',0),3);sd[3]+=profile.get('gyro_bias',0)
        queue.append(sd)
        if tick<delay:
            for _ in range(2): mujoco.mj_step(model,data)
            continue
        sample_sd=queue[tick-delay];age=delay*.002
        counts=np.rint(sample_sd[6:8]*counts_rev/(2*np.pi)).astype(np.int64)
        sample=n.Sensor(n.D3(*sample_sd[:3]),n.D3(*sample_sd[3:6]),age,(C.c_int64*2)(*counts),1)
        fn=lib.cb_estimator_reset if tick==delay else lib.cb_estimator_update;n.checked(fn(state,C.byref(sample),C.byref(est)))
        wheel_limit=spec.get('per_wheel_allocator_limit_nm',.63)
        requested=n.feedback(gain,[est.position,est.velocity,est.theta-nom,est.theta_dot]);limited=float(np.clip(requested,-2*wheel_limit,2*wheel_limit))
        n.checked(lib.cb_yaw_estimate(C.byref(yawstate),sample_sd[5],tick*.002-age,age,1,1,int(tick==delay),yawout));pd=pdctrl.command(0,0,yawout[1],sample_sd[5]);alloc=n.allocate(limited,pd.u_diff_request_nm,wheel_limit)
        torques=np.array([alloc.left_torque_nm,alloc.right_torque_nm]);duties=[];model_limited=False
        for i in range(2):
            duty=C.c_double();clipped=C.c_int()
            ok=voltage_lib.cb_voltage_model(torques[i],est.wheel_velocity[i],bus,c['R'],c['Kt'],c['Ke'],spec.get('command_no_load_current_a',c['I0']),spec.get('software_current_target_a',1.375),C.byref(duty),C.byref(clipped))
            if not ok: raise ValueError('C99 voltage model rejected case')
            duties.append(duty.value);model_limited|=bool(clipped.value)
        sat=abs(requested)>2*wheel_limit+1e-12 or model_limited
        consecutive=consecutive+1 if sat else 0;max_consecutive=max(consecutive,max_consecutive)
        for _ in range(2):
            # Physical plant reads true shaft speed for back EMF, never controller.
            voltage=bus*np.array(duties);target=(voltage-ke*data.qvel[6:8])/R
            current=target+(current-target)*np.exp(-.001*R/L)
            current=np.clip(current,-hard,hard) # profile-specific actual hardware regulator hypothesis
            data.ctrl[:]=kt*current
            mujoco.mj_step(model,data)
        mat=data.xmat[1].reshape(3,3);pitch_true=float(np.arctan2(mat[2,1],mat[2,2]));roll=float(np.arctan2(-mat[2,0],np.hypot(mat[2,1],mat[2,2])));error=pitch_true-nom
        # All following truth is post-hoc evaluator output only.
        gate|=abs(est.theta-nom)>.5;fall|=abs(error)>np.pi/4
        corners=np.array(p.get('diagnostic_base_corners_model_m',[[x,y,-.023] for x in [-.095,.095] for y in [-.14,.14]]))
        clearance=float((data.xpos[1]+corners@mat.T)[:,2].min());base_hit|=clearance<=.0005
        rows.append([data.time,est.position,est.velocity,est.theta,est.theta_dot,requested,limited,torques[0],torques[1],duties[0],duties[1],current[0],current[1],float(data.ctrl[0]),float(data.ctrl[1]),pitch_true,float(-data.qpos[1]),float(-data.qvel[1]),roll,float(sample_sd[0]),float(sample_sd[1]),float(sample_sd[2]),float(sample_sd[3]),float(sample_sd[4]),float(sample_sd[5]),float(counts[0]),float(counts[1]),age,float(sat),clearance])
        if fall or base_hit or not np.isfinite(rows[-1]).all(): break
    arr=np.array(rows);tail=arr[arr[:,0]>=arr[-1,0]-.5];cr=spec['criteria'];finite=bool(np.isfinite(arr).all())
    settled=bool(not fall and not base_hit and len(rows)>=round((spec['duration_s']-.01)/.002) and np.max(abs(tail[:,15]-nom))<=np.deg2rad(cr['settling_pitch_error_deg']) and np.max(abs(tail[:,4]))<=np.deg2rad(cr['settling_pitch_rate_deg_s']) and np.max(abs(tail[:,17]))<=cr['final_speed_m_s'])
    maxcurrent=float(abs(arr[:,11:13]).max());rmscurrent=float(np.sqrt(np.mean(arr[:,11:13]**2)));maxspeed=float(abs(arr[:,17]).max());sat_s=max_consecutive*.002
    return dict(profile=profile['id'],payload_kg=payload,initial_pitch_deg=pitch,duration_s=float(arr[-1,0]),finite=finite,fell=fall,firmware_tilt_gate_violation=gate,settled_original_bands=settled,peak_pitch_error_deg=float(np.rad2deg(abs(arr[:,15]-nom).max())),peak_true_speed_m_s=maxspeed,peak_signed_winding_current_magnitude_a=maxcurrent,rms_current_a=rmscurrent,peak_physical_motor_torque_nm=float(abs(arr[:,13:15]).max()),max_consecutive_command_saturation_s=sat_s,saturated_tick_fraction=float(arr[:,-2].mean()),base_contact=base_hit,minimum_base_clearance_m=float(arr[:,-1].min()),peak_roll_deg_posthoc=float(np.rad2deg(abs(arr[:,18]).max())),final_pitch_deg_posthoc=float(np.rad2deg(arr[-1,15])),final_position_m_posthoc=float(arr[-1,16]),final_speed_m_s_posthoc=float(arr[-1,17]),current_thermal_screen_pass=rmscurrent<=1.375,peak_current_exceeds_continuous_guidance=maxcurrent>1.375,speed_screen_pass=maxspeed<=.6,sustained_saturation_pass=sat_s<.1,pass_all=bool(finite and settled and not gate and maxspeed<=.6 and sat_s<.1 and rmscurrent<=1.375),controller_oracle_access=False),arr,xml

COLUMNS=['time_s','p_est_m','v_est_m_s','theta_est_rad','theta_dot_est_rad_s','sum_requested_nm','sum_limited_nm','allocated_left_nm','allocated_right_nm','duty_left','duty_right','physical_current_left_a','physical_current_right_a','physical_motor_torque_left_nm','physical_motor_torque_right_nm','pitch_posthoc_rad','p_posthoc_m','v_posthoc_m_s','roll_posthoc_rad','sensor_ax','sensor_ay','sensor_az','sensor_gx','sensor_gy','sensor_gz','sensor_count_l','sensor_count_r','sensor_age_s','command_saturated','base_clearance_posthoc_m']

def main():
    cli=argparse.ArgumentParser(description=__doc__);cli.add_argument('--output-dir',type=Path,required=True);cli.add_argument('--nominal-only',action='store_true');cli.add_argument('--reuse-control',type=Path);cli.add_argument('--disable-unidentified-friction-feedforward',action='store_true');a=cli.parse_args();reuse=a.reuse_control.resolve() if a.reuse_control else None;out=a.output_dir.resolve()
    if out.exists(): raise SystemExit('Refusing to overwrite any previous experiment directory')
    out.mkdir(parents=True);os.chdir(out);mujoco.set_mju_user_warning(lambda message: (out/'mujoco_warnings.log').open('a').write(str(message)+'\n'));p=json.loads((PROJECT/'hardware_parameters.json').read_text());spec=json.loads((D/'preregistration.json').read_text());frozen=json.loads((ROOT/'firmware/generated/frozen_config.json').read_text());dump(out/'parameters_input.json',p);dump(out/'preregistration_input.json',spec)
    sources=[ROOT/'firmware/generated/frozen_config.json',ROOT/'models/minisegway/mini_segway.xml',ROOT/'models/minisegway/reduced_twip.json',ROOT/'models/minisegway/lqr_baseline_config.json',ROOT/'firmware/boards/nucleo_g474re/board_math.c',ROOT/'firmware/boards/nucleo_g474re/board_io.c',ROOT/'ros2_ws/src/companionbot_control/native/src/control.c',ROOT/'ros2_ws/src/companionbot_control/native/src/estimator.c',Path(n.library()._name),Path(inspect.getfile(solve_discrete_are)),Path(inspect.getfile(cont2discrete)),Path(__file__),D/'preregistration.json']
    dump(out/'source_manifest.json',dict(python=sys.executable,python_version=sys.version,numpy=np.__version__,scipy=scipy.__version__,mujoco=mujoco.__version__,files=[dict(path=str(x),sha256=digest(x)) for x in sources]))
    dump(out/'historical_audit.json',historical_audit());design=json.loads(reuse.read_text()) if reuse else synthesize(p,frozen)
    if a.disable_unidentified_friction_feedforward:
        if not reuse: raise ValueError('Finite correction must reuse the single synthesized K')
        spec['command_no_load_current_a']=0.;spec['parameter_corrections_used']=1;design['parameter_correction_count']=1;design['voltage_model_no_load_current_compensation_a']=0.;design['correction']='Disable unmeasured discontinuous friction compensation; physical motor I0 friction unchanged';dump(out/'correction_input.json',json.loads((D/'finite_correction_registration.json').read_text()));dump(out/'preregistration_input.json',spec)
    dump(out/'hardware_control_r1.json',design);lib=get_voltage_library(out);results=[]
    profiles=spec['profiles'][:1] if a.nominal_only else spec['profiles']
    for profile in profiles:
        payloads=spec['rated_payload_kg']+(spec['stress_payload_kg'] if profile['id'] in spec['stress_profiles'] else [])
        for payload in payloads:
            for pitch in spec['initial_pitch_deg']:
                name=f"{profile['id']}_load{payload:g}_pitch{pitch:+g}";result,arr,xml=run_case(p,spec,profile,payload,pitch,design['K'],lib)
                result['trace']=f'{name}.npz';np.savez_compressed(out/result['trace'],trace=arr,columns=COLUMNS);(out/f'{name}.xml').write_text(xml);results.append(result)
                dump(out/'summary_partial.json',dict(cases=results));print(name,result['pass_all'],result['fell'],round(result['peak_pitch_error_deg'],3),round(result['peak_signed_winding_current_magnitude_a'],3),flush=True)
    summary=dict(version='v1-balance-closure-r1',synthesis_count=1,parameter_correction_count=int(a.disable_unidentified_friction_feedforward),HARDWARE_VERIFIED=False,plant_parameters_measured=False,controller_oracle_access=False,cases=results,rated_count=sum(x['payload_kg']!=1 for x in results),rated_pass=sum(x['payload_kg']!=1 and x['pass_all'] for x in results),stress_count=sum(x['payload_kg']==1 for x in results),stress_pass=sum(x['payload_kg']==1 and x['pass_all'] for x in results),all_rated_pass=all(x['pass_all'] for x in results if x['payload_kg']!=1),result_scope='Conditional sensitivity simulation only; no supplier tolerance guarantee and no production hardware output selected.')
    dump(out/'summary.json',summary)
if __name__=='__main__':main()
