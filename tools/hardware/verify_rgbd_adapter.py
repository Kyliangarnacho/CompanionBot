"""Real DDS / official Metadata software fixture, never a real D435 result.

Requires the reviewed realsense2_camera_msgs overlay. Does not launch a camera,
TF, navigation, authority or actuator. Qualified fixture evidence is explicitly
synthetic and is kept outside the production profile.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir',type=Path,required=True)
    args=cli.parse_args(); out=args.output_dir.resolve();out.mkdir(parents=True,exist_ok=True)
    if (out/'summary.json').exists():raise SystemExit('refuse overwrite evidence')
    os.environ.update(ROS_DOMAIN_ID='109',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOG_DIR=str(out/'ros_logs'))
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, CameraInfo
    from realsense2_camera_msgs.msg import Metadata
    from companionbot_interfaces.msg import RgbdFrameMetadata
    rclpy.init(); node=rclpy.create_node('rgbd_adapter_fixture',namespace='/rgbd_fixture')
    metadata=[]
    subscription=node.create_subscription(RgbdFrameMetadata,'rgbd/metadata',metadata.append,qos_profile_sensor_data)
    pubs={name:node.create_publisher(cls,topic,qos_profile_sensor_data) for name,cls,topic in
          [('color',Image,'camera/color/image_raw'),('depth',Image,'camera/aligned_depth_to_color/image_raw'),
           ('info',CameraInfo,'camera/color/camera_info'),('color_metadata',Metadata,'camera/color/metadata'),
           ('depth_metadata',Metadata,'camera/depth/metadata')]}
    checks={}; processes=[];handles=[]
    try:
        for qualified in (False,True):
            serial='software-fixture-only'; anchor=time.time_ns()
            evidence=out/'synthetic_timing_evidence.json';evidence.write_text('{"scope":"software_fixture_only","hardware_verified":false}')
            calibration=dict(schema_version=1,physical_rgbd_time_calibration_accepted=True,
                camera_serial=serial,host_clock_id='linux-boot:'+Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                camera_clock_domain='hardware_clock',mapping_id='software-fixture-only',device_anchor_s=10.,
                device_valid_from_s=9.,device_valid_until_s=30.,scale=1.,ros_anchor_ns=anchor,
                uncertainty_s=.001,synchronization_bound_s=.002,depth_counter_minus_color=2,
                evidence_files=[dict(path=str(evidence),sha256=hashlib.sha256(evidence.read_bytes()).hexdigest())])
            calibration_path=out/'synthetic_timing_calibration.json';calibration_path.write_text(json.dumps(calibration,indent=2))
            log=(out/f'adapter_{qualified}.txt').open('w');handles.append(log)
            command=[sys.executable,'-m','companionbot_bringup.hardware_rgbd','--ros-args','-r','__ns:=/rgbd_fixture',
                     '-p','camera_serial:='+serial]
            if qualified:command+=['-p','timing_calibration_file:='+str(calibration_path)]
            process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT);processes.append(process)
            deadline=time.monotonic()+8
            while any(p.get_subscription_count()!=1 for p in pubs.values()) and time.monotonic()<deadline:
                if process.poll() is not None:raise RuntimeError('adapter exited during discovery')
                rclpy.spin_once(node,timeout_sec=.02)
            if any(p.get_subscription_count()!=1 for p in pubs.values()):raise TimeoutError('DDS discovery failed')
            sequence=0
            def batch(counter_delta=2,reset=False):
                nonlocal sequence
                before=len(metadata);until=time.monotonic()+.6;last=0
                while time.monotonic()<until:
                    if process.poll() is not None:raise RuntimeError('adapter exited; inspect adapter log')
                    now=time.monotonic()
                    if now-last>.04:
                        last=now;sequence+=1;stamp_ns=time.time_ns()
                        seconds,nanoseconds=divmod(stamp_ns,1_000_000_000)
                        color=Image();color.header.stamp.sec=seconds;color.header.stamp.nanosec=nanoseconds
                        color.header.frame_id='fixture_color_optical_frame';color.width=4;color.height=3;color.encoding='rgb8';color.step=12;color.data=bytes(36)
                        depth=Image();depth.header=color.header;depth.width=4;depth.height=3;depth.encoding='16UC1';depth.step=8;depth.data=bytes(24)
                        info=CameraInfo();info.header=color.header;info.width=4;info.height=3;info.k=[4.,0.,1.5,0.,4.,1.,0.,0.,1.]
                        source_s=10+(stamp_ns-anchor)*1e-9
                        for name,image in [('color',color),('depth',depth),('info',info)]:pubs[name].publish(image)
                        for name,delta in [('color_metadata',0),('depth_metadata',counter_delta)]:
                            message=Metadata();message.header=color.header
                            message.json_data=json.dumps(dict(frame_number=(0 if reset else sequence)+delta,clock_domain='hardware_clock',frame_timestamp=source_s*1000))
                            pubs[name].publish(message)
                    rclpy.spin_once(node,timeout_sec=.005)
                return metadata[before:]
            rows=batch()
            if qualified:
                checks['qualified_mapping_produces_valid']=len(rows)>5 and all(m.valid for m in rows)
                checks['source_device_time_and_pair_identity']=all(m.color_source.clock_domain=='realsense_hardware_clock' and
                    m.color_source.sequence==m.depth_source.sequence and m.color_source.time_semantics=='rgbd_acquisition' and
                    m.color_source.source_time_s<30 and m.mapping_uncertainty_s==.001 for m in rows)
                bad=batch(counter_delta=3)
                checks['counter_mismatch_invalid']=len(bad)>5 and all(not m.valid and m.reason=='frame_counter_pairing_mismatch' for m in bad)
                reset=batch(reset=True)
                checks['counter_reset_requires_restart']=len(reset)>5 and all(not m.valid and 'reset' in m.reason for m in reset)
            else:
                checks['unqualified_mapping_reports_invalid']=len(rows)>5 and all(not m.valid and m.reason=='device_clock_and_sync_unqualified' for m in rows)
            process.send_signal(signal.SIGINT);process.wait(timeout=5)
            checks['clean_shutdown_' + str(qualified)] = process.returncode == 0
        report=dict(scope='synthetic data through official ROS Metadata and actual adapter/DDS',hardware_verified=False,
                    checks=checks,metadata_messages=len(metadata),passed=all(checks.values()))
        (out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
        if not report['passed']:raise SystemExit(1)
    finally:
        for process in processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:process.kill();process.wait()
        for handle in handles:handle.close()
        node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
