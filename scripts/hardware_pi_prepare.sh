#!/usr/bin/env bash
# Run on the Pi, with motor supply disconnected. Never enables a service or arm.
set -euo pipefail
companionbot_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$companionbot_root"
companionbot_variant="${1:-full}"
case "$companionbot_variant" in
  full|lite) ;;
  *) echo 'Usage: bash scripts/hardware_pi_prepare.sh [full|lite]' >&2; exit 2 ;;
esac
companionbot_deploy_output="$companionbot_root/models/minisegway/v1_hardware/build_run/deployment"
if [ "$companionbot_variant" = lite ]; then
  companionbot_deploy_output="$companionbot_root/models/minisegway/V1_Lite_Build_Release/results/deployment"
fi
mkdir -p "$companionbot_deploy_output"
test "$(dpkg --print-architecture)" = arm64 || { echo 'Requires native Ubuntu ARM64 Pi5' >&2; exit 2; }
source /etc/os-release
test "$ID:$VERSION_ID" = ubuntu:24.04 || { echo 'Requires Ubuntu 24.04' >&2; exit 2; }
sudo apt-get update
sudo apt-get install -y python3-venv python3-pip curl software-properties-common locales
if [ ! -x .venv/bin/python ]; then /usr/bin/python3 -m venv --system-site-packages .venv; fi
.venv/bin/python -c 'import sys; print(sys.executable); print(sys.version); assert sys.version_info[:2] == (3,12)'
.venv/bin/python -m pip --version
# Borrow the official ros2-apt-source package workflow, without shell-evaluating
# remote API text. Keep the exact downloaded package and identity in this project.
if ! apt-cache show ros-jazzy-ros-base >/dev/null 2>&1; then
  sudo add-apt-repository -y universe
  .venv/bin/python tools/hardware/deployment.py apt-source --output-dir "$companionbot_deploy_output"
  sudo dpkg -i "$companionbot_deploy_output/ros2-apt-source.deb"
  sudo apt-get update
fi
export LANG=C.UTF-8 LC_ALL=C.UTF-8
sudo apt-get install -y ros-jazzy-ros-base ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-image-geometry \
  ros-jazzy-tf2-geometry-msgs ros-jazzy-ament-cmake-python ros-jazzy-ament-cmake-pytest \
  ros-jazzy-rosidl-default-generators ros-jazzy-diagnostic-updater \
  python3-venv python3-dev python3-pip python3-colcon-common-extensions python3-rosdep \
  build-essential cmake ninja-build git pkg-config openocd gcc-arm-none-eabi libnewlib-arm-none-eabi \
  libusb-1.0-0-dev libudev-dev libssl-dev \
  libopencv-dev libeigen3-dev libasio-dev nlohmann-json3-dev pybind11-dev \
  portaudio19-dev libsndfile1 ffmpeg
# Runtime requirements retain their own canonical versions; CPU torch wheels on
# ARM64 are resolved explicitly, never x86/CUDA wheel URLs from the WSL machine.
.venv/bin/python -m pip install -r requirements-linux.txt
.venv/bin/python -m pip install -r firmware/requirements-commissioning.txt
.venv/bin/python -m pip install -e .
.venv/bin/python tools/hardware/deployment.py versions --output "$companionbot_deploy_output/prepared_versions.json"
echo 'Preparation complete. Add the operator to dialout and video, then log out/in.'
echo 'No service installed/enabled; motor output remains disabled.'
