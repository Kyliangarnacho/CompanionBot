"""Commissioning acceptance cannot turn absent/wrong-channel data into success."""
import math
import pytest
from tools.hardware.commission import inspect, encoder_check


def capture():
    return [{'kind': 'sensor', 'data': {
        'session_id': 42, 'sequence': i + 1, 'control_tick': 10 * (i + 1),
        'control_horizon_us': 20000 * (i + 1), 'board_faults': 128,
        'wheel_relative_angle_rad': [i * math.tau, 0.]}}
        for i in range(2)]


def test_absent_real_feedback_is_not_communication_pass():
    result = inspect([])
    assert not result['passed'] and not result['hardware_ready']
    assert 'no real MCU sensor telemetry received' in result['errors']


def test_manual_turn_cannot_validate_wrong_wheel_or_wrong_polarity():
    rows = capture()
    assert encoder_check(rows, 'left', 1)['passed']
    assert not encoder_check(rows, 'right', 1)['passed']
    assert not encoder_check(rows, 'left', -1)['passed']
    rows[-1]['data']['wheel_relative_angle_rad'][1] = 1.
    assert not encoder_check(rows, 'left', 1)['passed']


def test_reset_and_duplicated_samples_require_new_capture():
    rows = capture()
    rows[-1]['data']['session_id'] += 1
    with pytest.raises(ValueError, match='mixed MCU session'):
        encoder_check(rows, 'left', 1)
    rows = capture()
    rows[-1]['data']['sequence'] = rows[0]['data']['sequence']
    with pytest.raises(ValueError, match='duplicate/reordered'):
        encoder_check(rows, 'left', 1)
