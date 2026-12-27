"""Bounded PTY/real ROS test of hardware telemetry and diagnostic clock probes.

Every device byte is a software fixture. This cannot certify real sampling,
oscillator accuracy, IMU delay, actuator execution, or Pi5 runtime.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time
import tty


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output-dir',type=Path,required=True)
    args=cli.parse_args(); output=args.output_dir.resolve(); output.mkdir(parents=True,exist_ok=True)
    os.environ.update(ROS_DOMAIN_ID='108',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_LOG_DIR=str(output/'ros_logs'))
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from companionbot_interfaces.msg import BalanceState, McuFrame
    from diagnostic_msgs.msg import DiagnosticArray
    from companionbot_control.runtime.embedded_link import EmbeddedFrame,EmbeddedParser
    from ament_index_python.packages import get_package_prefix
    binary=Path(get_package_prefix('companionbot_control'))/'lib/companionbot_control/mcu_bridge'
    master,slave=pty.openpty(); tty.setraw(slave); fcntl.fcntl(master,fcntl.F_SETFL,os.O_NONBLOCK)
    rclpy.init(); node=rclpy.create_node('hardware_fixture_probe',namespace='/hardware_fixture')
    raw=[]; balance=[]; diag=[]
    subscriptions=[node.create_subscription(McuFrame,'mcu/sensors',raw.append,qos_profile_sensor_data),
        node.create_subscription(BalanceState,'state/balance',balance.append,qos_profile_sensor_data),
        node.create_subscription(DiagnosticArray,'diagnostics',lambda m:diag.extend(m.status),10)]
    log=(output/'bridge.log').open('w')
    proc=subprocess.Popen([str(binary),'--ros-args','-r','__ns:=/hardware_fixture',
        '-p','device:='+os.ttyname(slave),'-p','enable_clock_probe:=true',
        '-p','publish_device_spatial:=true','-p','geometry_id:=software-fixture-only',
        '-p','imu_source_uncertainty_s:=0.001201','-p','strict_device_watchdog:=true'],stdout=log,stderr=subprocess.STDOUT)
    parser=EmbeddedParser(); requests=[]; seq=0; latest_sensor=None; last_send=0
    def pump(duration, duplicates=False):
        nonlocal seq,latest_sensor,last_send
        until=time.monotonic()+duration
        while time.monotonic()<until:
            if proc.poll() is not None: raise RuntimeError('bridge exited; inspect bridge.log')
            now=time.monotonic()
            if now-last_send>.02:
                seq+=1; tick=seq*10; us=time.monotonic_ns()//1000
                status=struct.pack('<8I20f8I',*([0]*8),*([0.]*18+[float('nan')]*2),*([0]*8))
                os.write(master,EmbeddedFrame(128,77,seq,tick,status).to_wire())
                # Coherent source horizon, no GT or arrival-time substitution.
                values=[0.,0.,9.80665,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,0.,12.,0.,0.,0.,0.]
                payload=struct.pack('<IIQQQ19fI4f',1,7,us,us-500,us-100,*values,0,0.,0.,0.,0.)
                sensor=EmbeddedFrame(129,77,seq,tick,payload).to_wire()
                os.write(master,sensor)
                if duplicates:
                    os.write(master,sensor)
                    os.write(master,EmbeddedFrame(129,77,max(0,seq-1),max(0,tick-10),payload).to_wire())
                latest_sensor=sensor; last_send=now
            try: chunk=os.read(master,4096)
            except BlockingIOError: chunk=b''
            for frame in parser.feed(chunk):
                requests.append(frame)
                if frame.kind==6:
                    nonce=struct.unpack('<I',frame.payload)[0]; us=time.monotonic_ns()//1000
                    reply=struct.pack('<IQQ',nonce,us,us)
                    os.write(master,EmbeddedFrame(130,77,seq,seq*10,reply).to_wire())
            rclpy.spin_once(node,timeout_sec=0)
            time.sleep(.0001)
    try:
        pump(2); pump(1.2,duplicates=True)
        counters={item.key:item.value for status in diag for item in status.values}
        checks={'raw_sensor_DDS':len(raw)>10,'source_spatial_DDS':len(balance)>0,
                'diagnostic_clock_requests_only':bool(requests) and all(f.kind==6 for f in requests),
                'duplicate_and_reorder_rejected':int(counters.get('rejected_rx_sequence','0'))>0,
                'source_not_arrival':all(m.meta.clock_domain=='mcu_monotonic' and m.meta.source_id=='stm32:g474' for m in balance),
                'uncertainty_gate':all(.001201<=m.ros_time_uncertainty_s<=.002 for m in balance),
                'actual_hardware_ready_false':counters.get('hardware_execution_ready')=='false'}
        # Device status disappearance must end the strict hardware graph.
        checks['status_timeout_exits_nonzero']=proc.wait(timeout=2)!=0
        report={'kind':'software_PTY_real_rclcpp_DDS','hardware_verified':False,'checks':checks,
                'raw_sensor_messages':len(raw),'spatial_messages':len(balance),'clock_requests':len(requests),
                'diagnostics':counters,'passed':all(checks.values())}
        (output/'summary.json').write_text(json.dumps(report,indent=2)); print(json.dumps(report,indent=2))
        if not report['passed']: raise SystemExit(1)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT); proc.wait(timeout=5)
        log.close(); os.close(master); os.close(slave); node.destroy_node(); rclpy.shutdown()


if __name__=='__main__': main()
