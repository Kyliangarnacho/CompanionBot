"""Read-only commissioning: live status/sensors and manual encoder direction.

Does not publish, arm, clear faults, or infer measured torque from electrical data.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import time

from companionbot_control.runtime.embedded_link import EmbeddedFrame, decode_sensor_status, decode_status


FAULTS = {1: 'IMU', 2: 'encoder', 4: 'sensor_bus_SPI_or_I2C', 8: 'ADC', 16: 'bus_voltage',
          32: 'driver_nFAULT_or_overcurrent', 64: 'physical_estop', 128: 'qualification_missing'}


def inspect(rows):
    sensors = [row for row in rows if row['kind'] == 'sensor']
    statuses = [row for row in rows if row['kind'] == 'status']
    errors = []
    if not sensors:
        errors.append('no real MCU sensor telemetry received')
    if not statuses:
        errors.append('no real MCU safety status received')
    sessions = {row['data']['session_id'] for row in rows}
    if len(sessions) != 1:
        errors.append('MCU session unavailable/changed; restart with a fresh session')
    fault_mask = 0
    for row in sensors:
        data = row['data']
        fault_mask |= data['board_faults']
        if data['flags'] & 3 != 3:
            errors.append('IMU/encoder qualification or validity missing')
        values = (*data['accel_ros_m_s2'], *data['gyro_ros_rad_s'], *data['wheel_relative_angle_rad'])
        if not all(math.isfinite(value) for value in values):
            errors.append('nonfinite sensor observation')
    if fault_mask:
        errors.extend(name for mask, name in FAULTS.items() if fault_mask & mask)
    if any(row['data']['armed'] for row in statuses):
        errors.append('unexpected armed state during unpowered inspection')
    return {'check': 'read_only_unarmed_communication', 'passed': not errors,
            'errors': sorted(set(errors)), 'sensor_samples': len(sensors), 'status_samples': len(statuses),
            'board_fault_mask': fault_mask, 'last_sensor': sensors[-1]['data'] if sensors else None,
            'last_status': statuses[-1]['data'] if statuses else None,
            'physical_direction_verified': False, 'actual_torque_available': False,
            'temperature_available': False, 'hardware_ready': False}


def encoder_check(rows, side, turns):
    sensors = [row for row in rows if row['kind'] == 'sensor']
    if len(sensors) < 2:
        raise ValueError('at least two sensor samples required')
    if not math.isfinite(turns) or abs(turns) < .5 or abs(turns) > 5:
        raise ValueError('manual signed turns must have magnitude .5..5')
    data = [row['data'] for row in sensors]
    if len({row['session_id'] for row in data}) != 1:
        raise ValueError('mixed MCU session')
    previous = None
    for row in data:
        stamp = (row['sequence'], row['control_tick'], row['control_horizon_us'])
        if previous and any(now <= old for now, old in zip(stamp, previous)):
            raise ValueError('duplicate/reordered sensor capture')
        if row['board_faults'] & 7:
            raise ValueError('IMU/encoder/sensor-bus fault in capture')
        previous = stamp
    angles = [row['wheel_relative_angle_rad'] for row in data]
    if not all(len(row) == 2 and all(math.isfinite(v) for v in row) for row in angles):
        raise ValueError('nonfinite wheel-relative angles')
    index = 0 if side == 'left' else 1
    delta = [angles[-1][i] - angles[0][i] for i in range(2)]
    expected = turns * math.tau
    error = delta[index] / expected - 1
    other_range = max(row[1-index] for row in angles) - min(row[1-index] for row in angles)
    return {'check': 'manual_encoder_direction_and_scale', 'side': side, 'signed_turns': turns,
            'passed': abs(error) <= .05 and other_range <= .1,
            'delta_rad': delta, 'relative_scale_error': error, 'other_wheel_range_rad': other_range,
            'operator_condition': 'body fixed, only selected wheel turned; forward rotation is positive',
            'hardware_ready': False}


def capture(seconds, path):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from companionbot_interfaces.msg import McuFrame
    rclpy.init()
    node = rclpy.create_node('commission_read_only')
    rows = []
    with path.open('x') as stream:
        def receive(msg):
            decoder = decode_status if msg.kind == 128 else decode_sensor_status
            try:
                data = decoder(EmbeddedFrame(msg.kind, msg.session_id, msg.sequence_id,
                                             msg.control_tick, bytes(msg.payload)))
            except ValueError as exc:
                node.get_logger().error(str(exc))
                return
            row = {'kind': 'status' if msg.kind == 128 else 'sensor',
                   'host_receipt_monotonic_ns': time.monotonic_ns(), 'data': data}
            rows.append(row)
            stream.write(json.dumps(row, allow_nan=True)+'\n')
        subscriptions = [node.create_subscription(McuFrame, topic, receive, qos_profile_sensor_data)
                         for topic in ('/companionbot/mcu/rx', '/companionbot/mcu/sensors')]
        try:
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--capture-seconds', type=float)
    source.add_argument('--input', type=Path)
    parser.add_argument('--encoder-side', choices=('left', 'right'))
    parser.add_argument('--signed-turns', type=float)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    raw = args.output.with_suffix('.jsonl')
    if args.output.exists() or (args.capture_seconds is not None and raw.exists()):
        parser.error('refuse to overwrite commissioning evidence')
    if bool(args.encoder_side) != (args.signed_turns is not None):
        parser.error('--encoder-side and --signed-turns must be supplied together')
    if args.capture_seconds is not None and not 1 <= args.capture_seconds <= 30:
        parser.error('capture must be 1..30 seconds')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    try:
        rows = (capture(args.capture_seconds, raw) if args.capture_seconds is not None
                else [json.loads(line) for line in args.input.read_text().splitlines() if line])
        result = (encoder_check(rows, args.encoder_side, args.signed_turns)
                  if args.encoder_side else inspect(rows))
    except (ValueError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    args.output.write_text(json.dumps(result, indent=2, allow_nan=True)+'\n')
    print(json.dumps(result, indent=2, allow_nan=True))
    if not result['passed']:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
