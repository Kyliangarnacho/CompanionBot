"""Captured-source faults cannot become an accepted stationary calibration."""
import copy
import importlib.util
from pathlib import Path
import pytest
spec=importlib.util.spec_from_file_location('hardware_recording',Path(__file__).resolve().parents[1]/'tools/hardware/calibrate.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def rows():
    return [dict(session_id=77,host_clock_id='fixture',sequence=i,control_tick=i*10,
                 control_horizon_us=i*20000,imu_drdy_us=i*20000-500,imu_available_us=i*20000-100,
                 host_receipt_monotonic_ns=i*20000000,gyro_ros_rad_s=[.001,0,0],
                 accel_ros_m_s2=[0,0,9.80665],wheel_relative_angle_rad=[0,0],board_faults=128) for i in range(1,101)]


def test_proposal_retains_unaccepted_physical_status(tmp_path):
    proposal=module.stationary_proposal(rows(),tmp_path/'fixture.jsonl')
    assert not proposal['physical_sensor_calibration_accepted']
    assert proposal['gyro_bias_ros_rad_s'][0]==pytest.approx(.001)
    assert proposal['gyro_bias_board_rad_s']==pytest.approx([0.,-.001,0.])


@pytest.mark.parametrize('fault',['epoch','repeat','stale','gyro_motion','bad_gravity','board_fault'])
def test_bad_stationary_capture_rejected(tmp_path,fault):
    data=rows()
    if fault=='epoch':data[-1]['session_id']=78
    elif fault=='repeat':data[-1]=copy.deepcopy(data[-2])
    elif fault=='stale':data[-1]['imu_drdy_us']-=6000
    elif fault=='gyro_motion':
        for row in data:row['gyro_ros_rad_s']=[1,0,0]
    elif fault=='bad_gravity':
        for row in data:row['accel_ros_m_s2']=[0,0,0]
    else:data[-1]['board_faults']=1
    with pytest.raises(ValueError):module.stationary_proposal(data,tmp_path/'fixture.jsonl')
