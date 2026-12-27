"""Fixed PTY integration fixture for the production hardware motion owners.

Only the byte endpoint and observed device/navigation inputs are fixtures. Uses
real ROS ingress/service, the sole native MotionAuthority, TwoPathProducer,
C++ bridge, wire parser, cb_mcu_dispatch and cb_mcu_step. No physical readiness.
"""
import argparse
import ctypes as C
import fcntl
import json
import math
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import threading
import time
import tty


def main():
    cli=argparse.ArgumentParser(description=__doc__);cli.add_argument('--output-dir',required=True,type=Path)
    args=cli.parse_args();out=args.output_dir.resolve();out.mkdir(parents=True,exist_ok=True)
    if (out/'summary.json').exists():raise FileExistsError('preserve previous run; choose another output directory')
    os.environ.update(ROS_DOMAIN_ID='115',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOG_DIR=str(out/'ros_logs'))
    import rclpy
    from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
    from ament_index_python.packages import get_package_prefix
    from companionbot_follow import _native_runtime as native
    from companionbot_control._hardware_runtime import HardwareMotionRuntime
    from companionbot_control.runtime import native as n
    from companionbot_control.runtime.embedded_link import EmbeddedFrame,EmbeddedParser
    from companionbot_interfaces.srv import NavigationControl
    from geometry_msgs.msg import TwistStamped,PoseWithCovarianceStamped,TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    rclpy.init();node=rclpy.create_node('controller_server')
    cmd=node.create_publisher(TwistStamped,'/companionbot/navigation/cmd_vel',1)
    scan=node.create_publisher(LaserScan,'/companionbot/scan',qos_profile_sensor_data)
    odom=node.create_publisher(Odometry,'/companionbot/odom',qos_profile_sensor_data)
    pose=node.create_publisher(PoseWithCovarianceStamped,'/amcl_pose',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    tf=node.create_publisher(TFMessage,'/tf',100)
    client=node.create_client(NavigationControl,'/companionbot/navigation/control')
    master,slave=pty.openpty();tty.setraw(slave);fcntl.fcntl(master,fcntl.F_SETFL,os.O_NONBLOCK)
    bridge_log=(out/'bridge.log').open('w')
    binary=Path(get_package_prefix('companionbot_control'))/'lib/companionbot_control/mcu_bridge'
    bridge=subprocess.Popen([str(binary),'--ros-args','-r','__ns:=/companionbot','-p','device:='+os.ttyname(slave),
        '-p','allow_command_tx:=true','-p','enable_clock_probe:=true','-p','strict_device_watchdog:=true'],stdout=bridge_log,stderr=subprocess.STDOUT)
    authority=native.MotionAuthority('fixture-map','fixture-v1')
    ingress=native.NavigationIngressRuntime(authority,str(out),'/controller_server',False)
    runtime=HardwareMotionRuntime(authority,native.ProducerConfig(),True)
    parser=EmbeddedParser();mcu=n.NativeMCU(n.McuConfig(n.BrakeConfig(.002,.5,.8,1.),.15,.012,0.,.2,.8))
    start=time.monotonic();step=-1;first=None;seq=0;last_send=0;status_enabled=True;sensor_enabled=True
    events=[];history=[];checks={};session=77;sequence=0
    log=(out/'wire.jsonl').open('w')
    def pump(duration,velocity=None,yaw=.1,stale=False):
        nonlocal step,first,seq,last_send
        until=time.monotonic()+duration;last_health=0
        while time.monotonic()<until:
            if bridge.poll() is not None:raise RuntimeError('bridge terminated: inspect bridge.log')
            now=time.monotonic();tick=int((now-start)/.002)
            while step<tick:
                step+=1
                if first is not None and step>=first:
                    value=mcu.step(step,0.,0.,0.)
                    if step%10==0:history.append({'tick':step,'state':int(value.safety_state),'epoch':int(value.epoch),'reason':int(value.reason),'v':value.reference.v,'yaw':value.yaw_rate})
            try:chunk=os.read(master,4096)
            except BlockingIOError:chunk=b''
            for frame in parser.feed(chunk):
                if frame.kind==6:
                    us=time.monotonic_ns()//1000
                    os.write(master,EmbeddedFrame(130,session,seq,tick,struct.pack('<IQQ',struct.unpack('<I',frame.payload)[0],us,us)).to_wire())
                else:
                    raw=frame.c_frame();result=n.library().cb_mcu_dispatch(mcu.state,C.byref(raw),session,tick)
                    event={'kind':frame.kind,'sequence':frame.sequence_id,'tick':tick,'result':result}
                    if frame.kind==1:event['target_v']=struct.unpack_from('<f',frame.payload,44)[0]
                    events.append(event);log.write(json.dumps(event)+'\n')
                    if frame.kind==1 and result==0 and first is None:first=struct.unpack_from('<I',frame.payload,12)[0]
            if now-last_send>=.02:
                last_send=now;seq+=1;value=mcu.output
                if status_enabled:
                    payload=struct.pack('<8I20f8I',value.epoch,value.safety_state,value.reason,0,0,0,0,6,*([0.]*18+[math.nan]*2),*([0]*8))
                    os.write(master,EmbeddedFrame(128,session,seq,tick,payload).to_wire())
                if sensor_enabled:
                    us=int((start+tick*.002)*1e6)
                    values=[0.,0.,9.80665]+[0.]*11+[12.,math.nan,math.nan,0.,0.]
                    payload=struct.pack('<IIQQQ19fI4f',1,7,us,us-500,us-100,*values,0,0.,0.,0.,0.)
                    os.write(master,EmbeddedFrame(129,session,seq,tick,payload).to_wire())
            if now-last_health>=.02:
                last_health=now;stamp=node.get_clock().now().to_msg()
                s=LaserScan();s.header.stamp=stamp;s.header.frame_id='lidar_link';s.range_min=.05;s.range_max=8.;s.ranges=[4.]*360;scan.publish(s)
                d=Odometry();d.header.stamp=stamp;d.header.frame_id='odom';d.child_frame_id='base_footprint';d.pose.pose.orientation.w=1.;odom.publish(d)
                p=PoseWithCovarianceStamped();p.header.stamp=stamp;p.header.frame_id='map';p.pose.pose.orientation.w=1.;pose.publish(p)
                t=TransformStamped();t.header.stamp=stamp;t.header.frame_id='map';t.child_frame_id='odom';t.transform.rotation.w=1.;tf.publish(TFMessage(transforms=[t]))
                if velocity is not None:
                    c=TwistStamped();c.header.stamp=stamp
                    if stale:c.header.stamp.sec-=1
                    c.header.frame_id='base_footprint';c.twist.linear.x=velocity;c.twist.angular.z=yaw;cmd.publish(c)
            rclpy.spin_once(node,timeout_sec=0);time.sleep(.0002)
    def control(command,task='fixture-task'):
        nonlocal sequence
        sequence+=1
        req=NavigationControl.Request(task_id=task,source_epoch='fixture-agent-epoch',sequence=sequence,command=command,
            lease_duration_s=1.2,map_id='fixture-map',map_version='fixture-v1')
        future=client.call_async(req)
        deadline=time.monotonic()+1
        while not future.done() and time.monotonic()<deadline:pump(.005)
        if not future.done():raise RuntimeError('authority service timeout')
        answer=future.result();events.append({'control':command,'accepted':answer.accepted,'reason':answer.reason});return answer
    try:
        ingress.start();runtime.start();pump(1.5)
        checks['boot_static_reference_reaches_C99']=any(e.get('kind')==1 and e['result']==0 for e in events)
        checks['acquire_original_service']=control('ACQUIRE').accepted
        pump(.4,.12)
        checks['moving_C99_reference_and_yaw']=any(h['state']==0 and h['v']>0 and h['yaw']>0 for h in history)
        checks['stop_service']=control('STOP').accepted;pump(3.)
        checks['stop_C99_safe_hold']=mcu.output.safety_state==3
        before=len([e for e in events if e.get('kind')==5]);pump(.2,.12)
        checks['unleased_old_commands_never_resume']=before==len([e for e in events if e.get('kind')==5]) and mcu.output.safety_state==3
        checks['fresh_task_acquire']=control('ACQUIRE','fixture-new-task').accepted;pump(.4,.1)
        checks['explicit_new_task_resume_accepted']=any(e.get('kind')==5 and e['result']==0 for e in events) and mcu.output.safety_state==0
        checks['cancel_revokes_before_action_cancel']=control('STOP','fixture-new-task').accepted;pump(3.)
        checks['cancel_safe_hold']=mcu.output.safety_state==3
        checks['stale_task_acquire']=control('ACQUIRE','fixture-stale-task').accepted
        rejected_before=ingress.snapshot()['commands_rejected'];pump(.15,.1,stale=True)
        checks['stale_source_rejected']=ingress.snapshot()['commands_rejected']>rejected_before
        pump(.2,.1);pump(.4)
        checks['command_stream_expiry_revokes']=not authority.snapshot(False)['authorized']
        sensor_enabled=False;pump(.45)
        checks['sensor_stream_loss_rejected']=not authority.snapshot(False)['authorized']
        sensor_enabled=True;before=len([e for e in events if e.get('kind')==5]);pump(.3,.1)
        checks['stream_restore_does_not_restore_task']=before==len([e for e in events if e.get('kind')==5]) and not authority.snapshot(False)['authorized']
        session=78;pump(.08)
        try:runtime.check_health();checks['MCU_reboot_requires_explicit_restart']=False
        except RuntimeError:checks['MCU_reboot_requires_explicit_restart']=True
    finally:
        ingress.close();runtime.close()
        if bridge.poll() is None:bridge.send_signal(signal.SIGINT);bridge.wait(timeout=5)
        bridge_log.close();log.close();os.close(master);os.close(slave);node.destroy_node();rclpy.try_shutdown()
        report={'scope':'software fixture: production hardware owner/ROS/UART/C99; physical sensors/navigation observations supplied ONLY at fixture boundary',
            'hardware_verified':False,'checks':checks,'passed':bool(checks) and all(checks.values()),'runtime':json.loads(runtime.report_json()),'authority':authority.snapshot(False)}
        (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n');(out/'history.json').write_text(json.dumps(history,indent=2)+'\n')
        print(json.dumps(report,indent=2))
    if not report['passed']:raise SystemExit(1)
if __name__=='__main__':main()
