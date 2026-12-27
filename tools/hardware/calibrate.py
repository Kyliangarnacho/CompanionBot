"""Read-only hardware telemetry capture and stationary calibration proposal.

Never publishes commands; proposal is not physical acceptance or an arm token.
"""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from companionbot_control.runtime.embedded_link import EmbeddedFrame, decode_sensor_status


def stationary_proposal(rows, evidence_path):
    if len(rows) < 100:
        raise ValueError('need >=100 real captured frames, held stationary on a stand')
    epoch = {(row['session_id'], row['host_clock_id']) for row in rows}
    if len(epoch) != 1:
        raise ValueError('mixed MCU/host source epoch; record a new stationary session')
    previous = None
    for row in rows:
        identity = (row['sequence'], row['control_tick'], row['control_horizon_us'], row['host_receipt_monotonic_ns'])
        if previous and any(now <= old for now, old in zip(identity, previous)):
            raise ValueError('duplicate/reordered telemetry or source time')
        if row['imu_drdy_us'] > row['imu_available_us'] or row['imu_available_us'] > row['control_horizon_us']:
            raise ValueError('invalid sensor/source time order')
        if row['control_horizon_us'] - row['imu_drdy_us'] > 5000 or row['board_faults'] & 7:
            raise ValueError('stale IMU or board sensor fault')
        previous = identity
    gyro=np.array([row['gyro_ros_rad_s'] for row in rows]); accel=np.array([row['accel_ros_m_s2'] for row in rows])
    wheels=np.array([row['wheel_relative_angle_rad'] for row in rows])
    if gyro.shape[1:] != (3,) or accel.shape[1:] != (3,) or wheels.shape[1:] != (2,) or not np.isfinite(np.concatenate((gyro,accel,wheels),axis=1)).all():
        raise ValueError('nonfinite data; diagnose sensor validity first')
    gravity=float(np.linalg.norm(np.mean(accel,axis=0)))
    if np.max(np.std(gyro,axis=0))>.02 or np.linalg.norm(np.mean(gyro,axis=0))>.1 or np.max(np.ptp(wheels,axis=0))>.02 or not 8.8 <= gravity <= 10.8:
        raise ValueError('not stationary or gravity/units invalid; do not accept calibration')
    bias=np.mean(gyro,axis=0)
    return {'physical_sensor_calibration_accepted':False,'evidence_files':[str(Path(evidence_path).resolve())],
            'gyro_bias_ros_rad_s':bias.tolist(),
            'gyro_bias_board_rad_s':[float(bias[1]),float(-bias[0]),float(bias[2])],
            'gyro_bias_board_mapping':'core/IMU=[ROS_y,-ROS_x,ROS_z]; header GYRO_BIAS_X/Y/Z',
            'bias_semantics':'residual after loaded firmware bias; add board residual to known current header bias (default zero)',
            'gyro_std_rad_s':np.std(gyro,axis=0).tolist(),
            'mean_accel_ros_m_s2':np.mean(accel,axis=0).tolist(), 'mean_gravity_m_s2':gravity,
            'wheel_delta_rad':(wheels[-1]-wheels[0]).tolist(),
            'remaining':['six-face accel scale/axis check','manual 1-turn encoder count and direction',
                         'IMU DRDY/filter latency bound','motor polarity/current/voltage identification',
                         'physical local arm and emergency-stop checks']}


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    source=cli.add_mutually_exclusive_group(required=True)
    source.add_argument('--capture-seconds',type=float)
    source.add_argument('--input',type=Path)
    cli.add_argument('--output',type=Path,required=True)
    args=cli.parse_args()
    if args.output.exists():
        cli.error('refuse to overwrite evidence')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    if args.capture_seconds is not None:
        if not 1 <= args.capture_seconds <= 120:
            cli.error('capture duration must be 1..120 seconds')
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from companionbot_interfaces.msg import McuFrame
        rclpy.init(); node=rclpy.create_node('hardware_calibration_recorder')
        captured=0
        with args.output.open('x') as stream:
            def receive(msg):
                nonlocal captured
                data=decode_sensor_status(EmbeddedFrame(msg.kind,msg.session_id,msg.sequence_id,msg.control_tick,bytes(msg.payload)))
                data['host_receipt_monotonic_ns']=msg.host_deadline_monotonic_ns
                data['host_clock_id']=msg.host_clock_id
                stream.write(json.dumps(data,allow_nan=True)+'\n')
                captured+=1
            subscription=node.create_subscription(McuFrame,'/companionbot/mcu/sensors',receive,qos_profile_sensor_data)
            deadline=time.monotonic()+args.capture_seconds
            try:
                while time.monotonic()<deadline:
                    rclpy.spin_once(node,timeout_sec=.1)
            finally:
                node.destroy_node(); rclpy.shutdown()
        if not captured:
            cli.error('no MCU sensor samples captured; empty evidence retained')
        return
    if not args.input:
        cli.error('choose --capture-seconds or --input stationary JSONL')
    rows=[json.loads(line) for line in args.input.read_text().splitlines() if line]
    try:
        proposal=stationary_proposal(rows,args.input)
    except (KeyError, ValueError, TypeError) as exc:
        cli.error(str(exc))
    args.output.write_text(json.dumps(proposal,indent=2))


if __name__=='__main__': main()
