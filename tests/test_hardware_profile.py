"""Fault tests for actual deployment gates; no device emulation claims."""
import json
from pathlib import Path
import struct
import pytest
from companionbot_bringup.hardware_profile import load_profile, preflight, udev_rules
from companionbot_control.runtime.embedded_link import EmbeddedFrame, decode_sensor_status

ROOT=Path(__file__).resolve().parents[1]


def write_profile(tmp_path, **updates):
    profile=json.loads((ROOT/'hardware/pi5/profile.json').read_text())
    profile.update(updates)
    target=tmp_path/'profile.json'; target.write_text(json.dumps(profile))
    return target


def test_hardware_profile_cannot_enable_uncalibrated_motion(tmp_path):
    with pytest.raises(ValueError,match='motion'):
        load_profile(write_profile(tmp_path,motion_enabled=True))


def test_hardware_profile_no_default_udev_or_spatial(tmp_path):
    profile=load_profile(write_profile(tmp_path))
    with pytest.raises(ValueError,match='actual serial'):
        udev_rules(profile)
    with pytest.raises(ValueError,match='calibration'):
        load_profile(write_profile(tmp_path,publish_device_spatial=True))


def test_missing_devices_fail_closed(tmp_path):
    profile=load_profile(write_profile(tmp_path))
    result=preflight(profile,sys_root=tmp_path,check_platform=False,check_packages=False)
    assert not result['passed'] and len(result['errors'])==5
    assert result['hardware_verified'] is False and result['motion_enabled'] is False


def test_rules_bind_actual_serials_and_reject_injection(tmp_path):
    profile=load_profile(write_profile(tmp_path,mcu_usb_serial='STM32_1234',lidar_usb_serial='CP2102_4567',camera_usb_serial='123456789012'))
    rules=udev_rules(profile)
    assert 'ATTRS{serial}=="STM32_1234"' in rules and 'MODE="0660"' in rules
    assert 'ATTR{serial}=="123456789012"' in rules
    with pytest.raises(ValueError,match='invalid USB serial'):
        load_profile(write_profile(tmp_path,mcu_usb_serial='bad";exec'))


def test_sensor_extension_exact_schema_and_units():
    payload=struct.pack('<IIQQQ19fI4f',1,7,10000,9000,9500,*range(19),22,1.,2.,3.,4.)
    decoded=decode_sensor_status(EmbeddedFrame(129,55,1,5,payload))
    assert decoded['accel_ros_m_s2']==(0,1,2)
    assert decoded['wheel_relative_angle_rad']==(6,7)
    assert decoded['motor_current_a']==(15,16)
    assert decoded['board_faults']==22 and decoded['path_distance_m']==1
    assert decoded['actual_torque_available'] is False
    with pytest.raises(ValueError):
        decode_sensor_status(EmbeddedFrame(129,55,1,5,payload[:-1]))


def test_task_navigation_requires_calibrated_motion(tmp_path):
    with pytest.raises(ValueError,match="requires motion_enabled"):
        load_profile(write_profile(tmp_path,task_navigation_enabled=True))


def test_hardware_preflight_keeps_requested_and_observed_state_separate(tmp_path):
    profile=load_profile(write_profile(tmp_path))
    result=preflight(profile,sys_root=tmp_path,check_platform=False,check_packages=False)
    assert result['state']=='DISARMED' and result['requested_motion_enabled'] is False
    assert result['task_navigation_enabled'] is False and result['motion_enabled'] is False


def test_lite_requires_only_real_mcu_and_never_full_sensor_placeholders(tmp_path):
    profile=load_profile(write_profile(tmp_path,hardware_variant='v1_lite'))
    result=preflight(profile,sys_root=tmp_path,check_platform=False,check_packages=False)
    assert result['required_devices']==['mcu']
    assert not result['passed'] and len(result['errors'])==2
    assert all('lidar' not in error and 'camera' not in error for error in result['errors'])
    profile['mcu_usb_serial']='STM32_1234'
    rules=udev_rules(profile)
    assert 'companionbot/mcu' in rules and 'camera' not in rules and 'lidar' not in rules


def test_lite_cannot_enable_navigation_or_unmatched_hardware(tmp_path):
    with pytest.raises(ValueError,match='navigation is unavailable'):
        load_profile(write_profile(tmp_path,hardware_variant='v1_lite',task_navigation_enabled=True))
    with pytest.raises(ValueError,match='match evidence'):
        load_profile(write_profile(tmp_path,hardware_variant='v1_lite',motion_enabled=True))
    with pytest.raises(ValueError,match='hardware_variant'):
        load_profile(write_profile(tmp_path,hardware_variant='pretend_devices'))


def test_operator_motion_is_finite_and_bounded(tmp_path):
    from companionbot_bringup.hardware_profile import load_operator_motion
    path=tmp_path/'motion.json'
    path.write_text(json.dumps({'duration_s':2.,'linear_m_s':.05,'yaw_rad_s':-.15}))
    assert load_operator_motion(path)['linear_m_s']==.05
    for update in ({'duration_s':float('nan')},{'duration_s':6},{'duration_s':True},{'linear_m_s':-.1},{'linear_m_s':.11},{'yaw_rad_s':.21}):
        motion={'duration_s':2.,'linear_m_s':.05,'yaw_rad_s':0.}
        motion.update(update);path.write_text(json.dumps(motion))
        with pytest.raises(ValueError):load_operator_motion(path)


def test_lite_body_motion_requires_physical_calibration_without_publishing_false_spatial_state(tmp_path):
    # Explicit file fixtures check validation, never qualify a real device.
    evidence=tmp_path/'fixture.txt'; evidence.write_text('unit test only')
    match=tmp_path/'match.json';match.write_text(json.dumps({
        'configuration_id':'lite-fixture','software_hardware_match_accepted':True,
        'evidence_files':[str(evidence)]}))
    geometry=tmp_path/'geometry.json';geometry.write_text(json.dumps({'geometry_id':'fixture-geometry'}))
    description=tmp_path/'robot.urdf';description.write_text('<robot name="fixture"/>')
    calibration=tmp_path/'calibration.json'
    data={'physical_actuator_calibration_accepted':True,
          'physical_sensor_calibration_accepted':False,
          'physical_geometry_calibration_accepted':True,
          'geometry_id':'fixture-geometry','evidence_files':[str(evidence)]}
    calibration.write_text(json.dumps(data))
    path=write_profile(tmp_path,hardware_variant='v1_lite',motion_enabled=True,
        publish_device_spatial=False,hardware_configuration_id='lite-fixture',
        hardware_match_file=str(match),geometry_id='fixture-geometry',geometry_config=str(geometry),
        robot_description_file=str(description),calibration_file=str(calibration),
        imu_source_uncertainty_s=.0035)
    with pytest.raises(ValueError,match='physical sensor calibration'):
        load_profile(path)
    data['physical_sensor_calibration_accepted']=True;calibration.write_text(json.dumps(data))
    assert load_profile(path)['publish_device_spatial'] is False
    profile=json.loads(path.read_text());profile['publish_device_spatial']=True
    path.write_text(json.dumps(profile))
    with pytest.raises(ValueError,match='uncertainty'):
        load_profile(path)
