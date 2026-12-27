# Source from bash after hardware_pi_build.sh; keeps all logs in this project.
companionbot_hw_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$companionbot_hw_root/models/minisegway/v1_hardware/build_run/ros_logs}"
export CMAKE_PREFIX_PATH="$companionbot_hw_root/.venv/hardware/usr${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$companionbot_hw_root/.venv/hardware/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
source /opt/ros/jazzy/setup.bash
if [ -f "$companionbot_hw_root/.venv/hardware_ws/install/setup.bash" ]; then
  source "$companionbot_hw_root/.venv/hardware_ws/install/setup.bash"
fi
source "$companionbot_hw_root/scripts/env.sh"
unset companionbot_hw_root
