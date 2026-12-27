#!/usr/bin/env bash
set -euo pipefail
companionbot_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$companionbot_root"
companionbot_variant="${1:-full}"
case "$companionbot_variant" in
  full|lite) ;;
  *) echo 'Usage: bash scripts/hardware_pi_build.sh [full|lite]' >&2; exit 2 ;;
esac
companionbot_deploy_output="$companionbot_root/models/minisegway/v1_hardware/build_run/deployment"
if [ "$companionbot_variant" = lite ]; then
  companionbot_deploy_output="$companionbot_root/models/minisegway/V1_Lite_Build_Release/results/deployment"
fi
mkdir -p "$companionbot_deploy_output"
test "$(dpkg --print-architecture)" = arm64 || { echo 'Native ARM64 build required; not tested on this host' >&2; exit 2; }
.venv/bin/python -c 'import sys; print(sys.executable); print(sys.version); assert sys.version_info[:2] == (3,12)'
.venv/bin/python -m pip --version
source /opt/ros/jazzy/setup.bash
if [ "$companionbot_variant" = full ]; then
companionbot_vendor="$companionbot_root/.venv/hardware_ws"
companionbot_prefix="$companionbot_root/.venv/hardware/usr"
mkdir -p "$companionbot_vendor/src" "$companionbot_root/models/minisegway/v1_hardware/build_run/deployment"
# Third-party source stays in ignored .venv, never in repository source/CAD.
.venv/bin/python - "$companionbot_vendor" <<'PY'
import json, pathlib, subprocess, sys
base=pathlib.Path(sys.argv[1])
lock=json.loads(pathlib.Path('hardware/pi5/upstream.lock.json').read_text())
resolved={}
for name in ('librealsense','realsense_ros','sllidar_ros2'):
    entry=lock[name]; dest=base/('sdk' if name=='librealsense' else 'src')/name
    if dest.exists():
        if subprocess.check_output(['git','-C',str(dest),'status','--porcelain'],text=True).strip():
            raise SystemExit('Refuse to overwrite modified upstream '+str(dest))
    else:
        dest.parent.mkdir(parents=True,exist_ok=True)
        subprocess.run(['git','clone','--filter=blob:none','--no-checkout',entry['url'],str(dest)],check=True)
    subprocess.run(['git','-C',str(dest),'fetch','origin',entry['commit']],check=True)
    subprocess.run(['git','-C',str(dest),'checkout','--detach','FETCH_HEAD'],check=True)
    resolved[name]=subprocess.check_output(['git','-C',str(dest),'rev-parse','HEAD'],text=True).strip()
    if resolved[name] != entry['commit']:
        raise SystemExit('Upstream commit mismatch: '+name)
pathlib.Path('models/minisegway/v1_hardware/build_run/deployment/upstream_resolved.json').write_text(json.dumps(resolved,indent=2))
PY
cmake -S "$companionbot_vendor/sdk/librealsense" -B "$companionbot_vendor/sdk-build" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$companionbot_prefix" \
  -DFORCE_RSUSB_BACKEND=ON -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF \
  -DBUILD_UNIT_TESTS=OFF -DBUILD_WITH_CUDA=OFF
cmake --build "$companionbot_vendor/sdk-build" --parallel 2
cmake --install "$companionbot_vendor/sdk-build"
export CMAKE_PREFIX_PATH="$companionbot_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$companionbot_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
.venv/bin/python -m colcon --log-base "$companionbot_vendor/log" build --base-paths "$companionbot_vendor/src" \
  --build-base "$companionbot_vendor/build" --install-base "$companionbot_vendor/install" \
  --parallel-workers 1 --packages-up-to realsense2_camera sllidar_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release "-DPython3_EXECUTABLE=$companionbot_root/.venv/bin/python" -DBUILD_TESTING=OFF
source "$companionbot_vendor/install/setup.bash"
fi
bash scripts/build_ros.sh
dpkg-query -W > "$companionbot_deploy_output/apt_versions.tsv"
.venv/bin/python -m pip freeze > "$companionbot_deploy_output/python_versions.txt"
echo 'Native build complete; this is not hardware verification. Apply serial-specific udev rules and preflight.'
