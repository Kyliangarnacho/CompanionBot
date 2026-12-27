#!/usr/bin/env python3
"""Independent C replay and post-hoc evaluation of the bounded V1 campaign."""
from pathlib import Path
import ctypes as C
import hashlib
import importlib.util
import json
import subprocess
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from companionbot_control.runtime import native as n
ROOT=Path(__file__).resolve().parents[2]
D=ROOT/'models/minisegway/v1_hardware/design_closure/dynamics'
spec=importlib.util.spec_from_file_location('closure',ROOT/'tools/hardware/closure_dynamics.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)

def main():
    builds=D/'verification';builds.mkdir(exist_ok=True)
    src=ROOT/'ros2_ws/src/companionbot_control/native'
    libpath=builds/'libfresh_core.so'
    subprocess.run(['cc','-std=c99','-shared','-fPIC','-O2','-I'+str(src/'include'),*[str(src/'src'/x) for x in ['control.c','estimator.c','mcu.c','wire.c']],'-o',str(libpath),'-lm'],check=True)
    lib=C.CDLL(str(libpath));lib.cb_estimator_size.restype=C.c_size_t;lib.cb_estimator_init.argtypes=[C.c_void_p,C.POINTER(n.EstimatorConfig)]
    for f in ['cb_estimator_reset','cb_estimator_update']:getattr(lib,f).argtypes=[C.c_void_p,C.POINTER(n.Sensor),C.POINTER(n.Estimate)]
    lib.cb_feedback.argtypes=[C.POINTER(C.c_double),C.POINTER(C.c_double),C.POINTER(C.c_double)]
    results=[];allcount=0;allmax=0.;posthoc=[]
    for session in ['campaign_r1_run','campaign_r1_correction']:
        root=D/session;s=json.loads((root/'summary.json').read_text());p=json.loads((root/'parameters_input.json').read_text());ctrl=json.loads((root/'hardware_control_r1.json').read_text());registration=json.loads((root/'preregistration_input.json').read_text())
        frozen_manifest=json.loads((root/'source_manifest.json').read_text());changed=[]
        # The experiment tool changed only to add the single pre-registered
        # correction; original source SHA remains archived. Frozen robot inputs
        # and exact C source/library bytes must still match.
        for f in frozen_manifest['files']:
            path=Path(f['path'])
            if path.name=='closure_dynamics.py':continue
            if hashlib.sha256(path.read_bytes()).hexdigest()!=f['sha256']:changed.append(str(path))
        count=0;maxerr=0.;finite=True;thermal_changes=0;peak_wheel_rms=0.
        actual_script=root/'closure_dynamics_executed.py';expected_script=next(f['sha256'] for f in frozen_manifest['files'] if f['path'].endswith('/closure_dynamics.py'));assert hashlib.sha256(actual_script.read_bytes()).hexdigest()==expected_script
        for case in s['cases']:
            z=np.load(root/case['trace']);arr=z['trace'];assert z['columns'].tolist()==m.COLUMNS
            finite &= bool(np.isfinite(arr).all());assert len(arr)==4000-registration['profiles'][next(i for i,v in enumerate(registration['profiles']) if v['id']==case['profile'])].get('delay_ticks',0)
            est=n.Estimate();state=C.create_string_buffer(lib.cb_estimator_size());cfg=n.EstimatorConfig(.002,.5,80,3200,.045,.05,.25,1,1,1,1);n.checked(lib.cb_estimator_init(state,C.byref(cfg)))
            for index,row in enumerate(arr):
                sensor=n.Sensor(n.D3(*row[19:22]),n.D3(*row[22:25]),row[27],(C.c_int64*2)(*map(int,row[25:27])),1)
                fn=lib.cb_estimator_reset if index==0 else lib.cb_estimator_update;n.checked(fn(state,C.byref(sensor),C.byref(est)))
                fb=C.c_double();n.checked(lib.cb_feedback(n.D4(*ctrl['K']),n.D4(est.position,est.velocity,est.theta-ctrl['nominal_pitch_rad'],est.theta_dot),C.byref(fb)))
                error=np.max(abs(np.array([est.position,est.velocity,est.theta,est.theta_dot,fb.value])-row[[1,2,3,4,5]]));maxerr=max(maxerr,float(error));count+=1
            # Oracle equilibrium is evaluator-only and cannot enter controller.
            profile=next(x for x in registration['profiles'] if x['id']==case['profile']);mb,com,I=m.aggregate(p);mb*=profile.get('mass_scale',1);com*=profile.get('height_scale',1)
            load=case['payload_kg'];x=profile.get('payload_x_m',0);zload=p['payload']['center_xyz_m'][2]
            theta_eq=-np.arctan2(mb*com[0]+load*x,mb*com[2]+load*zload)
            tail=arr[-250:];res=np.rad2deg(tail[:,15]-theta_eq)
            per_wheel_rms=np.sqrt(np.mean(arr[:,11:13]**2,axis=0));thermal_changes+=bool(case['current_thermal_screen_pass']!=bool(per_wheel_rms.max()<=1.375));peak_wheel_rms=max(peak_wheel_rms,float(per_wheel_rms.max()))
            posthoc.append(dict(session=session,profile=case['profile'],payload_kg=load,initial_pitch_deg=case['initial_pitch_deg'],theta_eq_rad_posthoc_only=float(theta_eq),final_half_second_peak_eq_residual_deg=float(abs(res).max()),final_half_second_peak_rate_deg_s=float(np.rad2deg(abs(tail[:,4]).max())),final_half_second_peak_speed_m_s=float(abs(tail[:,17]).max()),original_strict_pass=case['pass_all'],per_wheel_rms_current_a=per_wheel_rms.tolist(),max_wheel_rms_current_a=float(per_wheel_rms.max()),per_wheel_thermal_screen_pass=bool(per_wheel_rms.max()<=1.375)))
        results.append(dict(session=session,cases=len(s['cases']),replayed_ticks=count,fresh_source_replay_max_absolute_error=maxerr,finite_all=finite,per_wheel_thermal_pass_changes=thermal_changes,max_single_wheel_rms_a=peak_wheel_rms,executed_script_snapshot_sha_matches=True,protected_source_changes=changed,passed=maxerr==0 and not changed and finite))
        allcount+=count;allmax=max(allmax,maxerr)
    assert results[0]['passed'] and results[1]['passed'];assert all(x['per_wheel_thermal_pass_changes']==0 for x in results)
    a=json.loads((D/'campaign_r1_run/hardware_control_r1.json').read_text());b=json.loads((D/'campaign_r1_correction/hardware_control_r1.json').read_text());assert a['K']==b['K'] and a['Q_diag']==b['Q_diag'] and a['R']==b['R']
    assert (D/'campaign_r1_run/parameters_input.json').read_bytes()==(D/'campaign_r1_correction/parameters_input.json').read_bytes()
    result=dict(passed=True,campaigns=results,total_replayed_ticks=allcount,max_absolute_error=allmax,synthesis_count=1,parameter_correction_count=1,physical_parameters_identical=True,hardware_verified=False)
    m.dump(builds/'verification.json',result);m.dump(builds/'posthoc_equilibria.json',posthoc)
    fig,axs=plt.subplots(2,2,figsize=(11,8),sharex=True)
    names=['nominal_load0.25_pitch+5','rotor_inertia_high_load0_pitch+0','payload_front_load0.25_pitch+5','combined_adverse_load0.25_pitch-5']
    for ax,name in zip(axs.flat,names):
        for session,label in [('campaign_r1_run','I0 command 0.2 A'),('campaign_r1_correction','I0 command 0 A; physical I0 unchanged')]:
            ar=np.load(D/session/f'{name}.npz')['trace'];ax.plot(ar[:,0],np.rad2deg(ar[:,15]-a['nominal_pitch_rad']),label=label,lw=1)
        ax.axhspan(-.5,.5,color='green',alpha=.1);ax.set_title(name,fontsize=9);ax.set_ylabel('Pitch minus fixed nominal (deg)');ax.grid(alpha=.2)
    axs[1,0].set_xlabel('time (s)');axs[1,1].set_xlabel('time (s)');axs[0,0].legend(fontsize=7);fig.tight_layout();fig.savefig(builds/'pitch_comparison.png',dpi=160);plt.close(fig)
    fig,axs=plt.subplots(3,1,figsize=(10,8),sharex=True)
    ar=np.load(D/'campaign_r1_correction/nominal_load0.25_pitch-5.npz')['trace'];axs[0].plot(ar[:,0],np.rad2deg(ar[:,15]));axs[0].set_ylabel('Pitch (deg)');axs[1].plot(ar[:,0],ar[:,11],label='physical current L');axs[1].plot(ar[:,0],ar[:,12],label='physical current R');axs[1].axhline(1.375,color='r',ls='--');axs[1].axhline(-1.375,color='r',ls='--');axs[1].set_ylabel('Winding current (A)');axs[1].legend();axs[2].plot(ar[:,0],ar[:,5],label='requested sum');axs[2].plot(ar[:,0],ar[:,7]+ar[:,8],label='allocated sum');axs[2].plot(ar[:,0],ar[:,13]+ar[:,14],label='physical motor torque sum');axs[2].set_ylabel('Torque (Nm)');axs[2].legend();axs[2].set_xlabel('time (s)');fig.tight_layout();fig.savefig(builds/'nominal_rated_actuation.png',dpi=160);plt.close(fig)
    print(json.dumps(result,indent=2))
if __name__=='__main__':main()
