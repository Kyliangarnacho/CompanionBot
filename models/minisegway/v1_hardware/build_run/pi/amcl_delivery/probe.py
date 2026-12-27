import os,json,time,subprocess,signal
from pathlib import Path
os.environ.update(ROS_DOMAIN_ID='117',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
out=Path('models/minisegway/v1_hardware/build_run/pi/amcl_delivery');out.mkdir(parents=True,exist_ok=True)
os.environ['ROS_LOG_DIR']=str(out.resolve()/'ros_logs')
import sys
binding=sys.argv[1]
log=(out/'launch.log').open('w')
proc=subprocess.Popen([sys.executable,'/opt/ros/jazzy/bin/ros2','launch','companionbot_bringup','retail_simulation.launch.py','mode:=localization','navigation_bindings:='+binding,'set_initial_pose:=true','duration_s:=10.0','finish_grace_s:=0.25','output_dir:='+str((out/'simulation').resolve())],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();node=rclpy.create_node('late_amcl_pose_delivery_probe')
retained=[];volatile=[];start=time.monotonic()
try:
 while time.monotonic()-start<4.:rclpy.spin_once(node,timeout_sec=.02)
 joined=time.monotonic();
 a=node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:retained.append(dict(stamp_s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,arrival_monotonic=time.monotonic())),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
 b=node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',lambda m:volatile.append(dict(stamp_s=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,arrival_monotonic=time.monotonic())),10)
 while time.monotonic()-start<9.:rclpy.spin_once(node,timeout_sec=.02)
 report=dict(joined_monotonic=joined,retained=retained,volatile=volatile,endpoints=[dict(name=e.node_name,namespace=e.node_namespace,durability=str(e.qos_profile.durability)) for e in node.get_publishers_info_by_topic('/amcl_pose')]);(out/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
finally:
 proc.send_signal(signal.SIGINT);proc.wait(timeout=8);log.close();node.destroy_node();rclpy.try_shutdown()
