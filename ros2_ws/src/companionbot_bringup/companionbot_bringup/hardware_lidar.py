"""Qualify the upstream scan timestamp without pretending it is device time.

SLAMTEC sllidar_node 1.0.1 stamps before grabScanDataHq; a measured per-boot
correction and bound are required before this adapter publishes navigation scan.
"""
import json
import math
from pathlib import Path
import time


def load_calibration(path, serial):
    data=json.loads(Path(path).read_text())
    boot=Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    if (data.get('schema_version')!=1 or data.get('accepted') is not True or
        data.get('usb_serial')!=serial or data.get('linux_boot_id')!=boot or
        data.get('driver_version')!='1.0.1' or not data.get('evidence_files')):
        raise ValueError('LiDAR acquisition timestamp calibration unavailable for this device/boot/driver')
    for name in ('header_to_first_ray_s','uncertainty_s'):
        if not isinstance(data.get(name),(float,int)) or not math.isfinite(data[name]):
            raise ValueError('nonfinite lidar timing calibration')
    if not 0<=data['uncertainty_s']<=.02 or abs(data['header_to_first_ray_s'])>.3:
        raise ValueError('LiDAR acquisition bound outside supported envelope')
    if any(not Path(p).is_file() for p in data['evidence_files']):
        raise ValueError('missing LiDAR timestamp calibration evidence')
    return data


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus
    class Adapter(Node):
        def __init__(self):
            super().__init__('hardware_lidar')
            path=self.declare_parameter('timing_calibration_file','').value
            serial=self.declare_parameter('usb_serial','').value
            self.calibration=load_calibration(path,serial) if path else None
            self.pub=self.create_publisher(LaserScan,'scan',qos_profile_sensor_data)
            self.diag=self.create_publisher(DiagnosticArray,'diagnostics',10)
            self.last=0
            self.sub=self.create_subscription(LaserScan,'hardware/raw_scan',self.receive,qos_profile_sensor_data)
            self.timer=self.create_timer(1.,self.status)
        def receive(self,msg):
            self.last=time.monotonic()
            if self.calibration is None:
                return
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9+self.calibration['header_to_first_ray_s']
            age=self.get_clock().now().nanoseconds*1e-9-stamp
            if (msg.header.frame_id!='lidar_link' or not -.02<=age<=.35 or
                not .05<=msg.scan_time<=.3 or len(msg.ranges)<2):
                return
            ns=round(stamp*1e9);msg.header.stamp.sec=ns//1000000000;msg.header.stamp.nanosec=ns%1000000000
            self.pub.publish(msg)
        def status(self):
            fresh=time.monotonic()-self.last<.35
            status=DiagnosticStatus(name=self.get_fully_qualified_name(),level=0 if fresh and self.calibration else 1,
                message='qualified scan' if fresh and self.calibration else 'DISARMED: LiDAR timing calibration unavailable' if fresh else 'LiDAR scan unavailable')
            self.diag.publish(DiagnosticArray(status=[status]))
    rclpy.init(args=args);node=Adapter()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()
