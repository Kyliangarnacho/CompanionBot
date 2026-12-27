#!/usr/bin/env bash
set -euo pipefail
companionbot_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$companionbot_root"
.venv/bin/python -c 'import sys; print(sys.executable); print(sys.version)'
.venv/bin/python -m pip --version
.venv/bin/python tools/embedded/fetch_upstream.py --verify-only
.venv/bin/python tools/embedded/fetch_imu.py --verify-only
.venv/bin/python tools/embedded/export_frozen_config.py --check
.venv/bin/python tools/embedded/configure_hardware.py --check-default
.venv/bin/python tools/embedded/generate_board_projects.py --check
companionbot_firmware_build="${1:-$companionbot_root/models/minisegway/v1_hardware/results/firmware/arm_build}"
companionbot_calibration="${2:-$companionbot_root/firmware/boards/nucleo_g474re/hardware_calibration.h}"
companionbot_calibration="$(realpath -- "$companionbot_calibration")"
companionbot_arm_gcc_root="${COMPANIONBOT_ARM_GCC_ROOT:-$companionbot_root/.venv/embedded/native/usr}"
cmake -S firmware -B "$companionbot_firmware_build" \
  -DCMAKE_TOOLCHAIN_FILE="$companionbot_root/firmware/cmake/arm-none-eabi.cmake" -DCMAKE_BUILD_TYPE=Release \
  -DARM_GCC_ROOT="$companionbot_arm_gcc_root" \
  -DCB_HARDWARE_CALIBRATION_HEADER="$companionbot_calibration"
cmake --build "$companionbot_firmware_build" -j 4

.venv/bin/python tools/embedded/firmware_manifest.py --build-dir "$companionbot_firmware_build" --calibration "$companionbot_calibration"
