"""Real drivers/MCU transport; the sole application owns task authority/producer."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from companionbot_bringup.hardware_profile import load_profile, preflight, required_devices
from companionbot_bringup.processes import exit_with_runtime


def start(context):
    profile = load_profile(LaunchConfiguration("profile_file").perform(context))
    result = preflight(profile)
    if not result["passed"]:
        raise RuntimeError("hardware preflight failed: " + "; ".join(result["errors"]))
    devices = required_devices(profile)
    nodes = [
        Node(package="companionbot_control", executable="mcu_bridge", namespace="companionbot",
             parameters=[{"device": profile["mcu_device"], "baud": 921600,
                          "allow_command_tx": profile["motion_enabled"], "enable_clock_probe": True, "strict_device_watchdog": True,
                          "publish_device_spatial": profile["publish_device_spatial"],
                          "imu_source_uncertainty_s": profile["imu_source_uncertainty_s"],
                          "geometry_id": profile["geometry_id"], "use_sim_time": False}], output="screen")]
    if "lidar" in devices:
        nodes.append(Node(package="sllidar_ros2", executable="sllidar_node", namespace="companionbot",
             parameters=[{"channel_type": "serial", "serial_port": profile["lidar_device"],
                          "serial_baudrate": 115200, "frame_id": "lidar_link", "inverted": False,
                          "angle_compensate": True, "scan_frequency": 5.5}],
             remappings=[("scan", "hardware/raw_scan")], output="screen"))
    if "camera" in devices:
        nodes.append(Node(package="realsense2_camera", executable="realsense2_camera_node", name="camera", namespace="companionbot",
             parameters=[{"serial_no": "_" + profile["camera_usb_serial"], "device_type": "D435",
                          "enable_color": True, "enable_depth": True, "enable_sync": True,
                          "rgb_camera.color_profile": "640x480x15", "depth_module.depth_profile": "640x480x15",
                          "align_depth.enable": True, "publish_tf": False, "diagnostics_period": 1.0,
                          "wait_for_device_timeout": 5.0, "reconnect_timeout": 0.0,
                          "pointcloud.enable": False}], output="screen"))
    if "lidar" in devices:
        nodes.append(Node(package="companionbot_bringup", executable="hardware_lidar", namespace="companionbot",
                      parameters=[{"usb_serial":profile["lidar_usb_serial"], "timing_calibration_file":profile.get("lidar_timing_calibration_file", ""), "use_sim_time":False}],output="screen"))
    if profile.get("geometry_config") and profile["publish_device_spatial"]:
        nodes.append(Node(package="companionbot_control",executable="spatial_state",namespace="companionbot",
            parameters=[{"use_sim_time":False,"geometry_config":profile["geometry_config"],"expected_source_id":"stm32:g474",
                         "expected_clock_domain":"mcu_monotonic","expected_device_mapping_id":"uart-four-timestamp:v1"}],output="screen"))
    if profile.get("robot_description_file") and profile["publish_device_spatial"]:
        from pathlib import Path
        nodes.append(Node(package="robot_state_publisher",executable="robot_state_publisher",namespace="companionbot",
            parameters=[{"robot_description":Path(profile["robot_description_file"]).read_text(),"use_sim_time":False}],output="screen"))
    if "camera" in devices:
        nodes.append(Node(package="companionbot_bringup", executable="hardware_rgbd", namespace="companionbot",
                      parameters=[{"camera_serial": profile["camera_usb_serial"],
                                   "timing_calibration_file": profile.get("rgbd_timing_calibration_file", ""),
                                   "use_sim_time": False}], output="screen"))
    if devices != ("mcu",):
        nodes.append(Node(package="companionbot_bringup", executable="hardware_device_guard", namespace="companionbot", output="screen"))
    extra=[]
    if profile.get("task_navigation_enabled"):
        from companionbot_contracts.navigation_map import load_map_binding
        from ament_index_python.packages import get_package_share_directory
        from launch.actions import IncludeLaunchDescription
        from launch.launch_description_sources import PythonLaunchDescriptionSource
        from pathlib import Path
        binding=load_map_binding(profile["navigation_bindings"])
        extra.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory("companionbot_bringup"))/"launch/navigation.launch.py")),
            launch_arguments={"map_yaml":binding["map_yaml"],"use_sim_time":"false","navigation_geometry_config":profile["navigation_geometry_config"]}.items()))
    return [*extra,*nodes, *(RegisterEventHandler(OnProcessExit(target_action=node, on_exit=exit_with_runtime)) for node in nodes)]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("profile_file"), OpaqueFunction(function=start)])
