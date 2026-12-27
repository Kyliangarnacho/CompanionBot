"""Synthetic SDK metadata fixtures test source contracts, not D435 accuracy."""
import hashlib
import json
from pathlib import Path
import pytest
from companionbot_bringup.hardware_rgbd import parse_metadata, load_calibration, evaluate_pair


def calibration(tmp_path):
    evidence=tmp_path/'scope.json'; evidence.write_text('{"kind":"software_fixture_only"}')
    return dict(schema_version=1, physical_rgbd_time_calibration_accepted=True,
                camera_serial='fixture1234',host_clock_id='boot:fixture',camera_clock_domain='hardware_clock',
                mapping_id='fixture-only',device_anchor_s=10.,device_valid_from_s=9.,device_valid_until_s=11.,
                scale=1.,ros_anchor_ns=20_000_000_000,uncertainty_s=.001,synchronization_bound_s=.003,
                depth_counter_minus_color=2,
                evidence_files=[dict(path=str(evidence),sha256=hashlib.sha256(evidence.read_bytes()).hexdigest())])


def record(frame=10, milliseconds=10000, domain='hardware_clock'):
    return parse_metadata(json.dumps(dict(frame_number=frame,frame_timestamp=milliseconds,
                                         clock_domain=domain,sensor_timestamp=10000000)))


def test_official_timestamp_milliseconds_and_unknown_domain():
    assert record()['source_time_s']==10
    for invalid in [dict(frame_number=True,frame_timestamp=1,clock_domain='hardware_clock'),
                    dict(frame_number=1,frame_timestamp=float('nan'),clock_domain='hardware_clock'),
                    dict(frame_number=1,frame_timestamp=10,clock_domain='arrival')]:
        with pytest.raises(ValueError): parse_metadata(json.dumps(invalid))


def test_equal_headers_and_enable_sync_cannot_qualify_device():
    assert evaluate_pair(record(),record(12),20_000_000_000,20_001_000_000,None)==(False,'device_clock_and_sync_unqualified')
    assert evaluate_pair(record(),None,20_000_000_000,20_001_000_000,None)==(False,'device_metadata_missing')


def test_measured_clock_counter_relationship_required(tmp_path):
    c=calibration(tmp_path)
    assert evaluate_pair(record(),record(12),20_000_000_000,20_001_000_000,c)==(True,'ok_measured_device_mapping')
    assert evaluate_pair(record(),record(13),20_000_000_000,20_001_000_000,c)[1]=='frame_counter_pairing_mismatch'
    assert evaluate_pair(record(),record(12,domain='global_time'),20_000_000_000,20_001_000_000,c)[1]=='device_clock_domains_differ'


def test_calibration_expires_and_does_not_hide_driver_time_error(tmp_path):
    c=calibration(tmp_path)
    assert evaluate_pair(record(milliseconds=12000),record(12,12000),22_000_000_000,22_001_000_000,c)[1]=='device_epoch_or_calibration_interval_changed'
    assert evaluate_pair(record(),record(12),20_003_000_000,20_004_000_000,c)[1]=='driver_header_exceeds_measured_mapping_bound'
    assert evaluate_pair(record(),record(12),20_000_000_000,20_200_000_001,c)[1]=='source_future_or_stale'
    assert evaluate_pair(record(),record(12),20_000_000_000,19_999_999_999,c)[1]=='source_future_or_stale'


def test_calibration_evidence_and_host_epoch_are_bound(tmp_path):
    c=calibration(tmp_path); path=tmp_path/'timing.json'; path.write_text(json.dumps(c))
    assert load_calibration(path,'fixture1234','boot:fixture')['mapping_id']=='fixture-only'
    with pytest.raises(ValueError,match='epoch'):load_calibration(path,'fixture1234','another-boot')
    Path(c['evidence_files'][0]['path']).write_text('changed')
    with pytest.raises(ValueError,match='changed'):load_calibration(path,'fixture1234','boot:fixture')


def test_broad_sync_window_cannot_be_certified(tmp_path):
    c=calibration(tmp_path); c['synchronization_bound_s']=.006
    path=tmp_path/'timing.json';path.write_text(json.dumps(c))
    with pytest.raises(ValueError,match='contract'): load_calibration(path,'fixture1234','boot:fixture')
