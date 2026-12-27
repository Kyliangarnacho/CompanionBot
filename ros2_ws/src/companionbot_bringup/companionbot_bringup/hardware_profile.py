"""Real-device, unarmed diagnostics owned by the sole formal application.

No fake devices or implicit serial selection. The sole native authority and
producer own command liveness; the MCU alone owns control and physical arm.
"""
from __future__ import annotations
import json
import os
from pathlib import Path
import platform
import re
import signal
import stat
import subprocess
import time
import math
import threading
import xml.etree.ElementTree as ET


def required_devices(profile):
    """Explicit purchased device set. Absence of a variant preserves V1 Full."""
    variant = profile.get("hardware_variant", "v1_full")
    if variant not in ("v1_full", "v1_lite"):
        raise ValueError("unsupported hardware_variant")
    return ("mcu",) if variant == "v1_lite" else ("mcu", "lidar", "camera")


def load_profile(path):
    profile = json.loads(Path(path).read_text())
    if profile.get("schema_version") != 1:
        raise ValueError("unsupported hardware profile schema")
    devices = required_devices(profile)
    if profile.get("hardware_variant") == "v1_lite" and profile.get("task_navigation_enabled"):
        raise ValueError("V1-Lite has no LiDAR/camera: task navigation is unavailable")
    if type(profile.get("motion_enabled")) is not bool:
        raise ValueError("motion_enabled must be an explicit boolean")
    if profile["motion_enabled"]:
        if profile.get("hardware_variant") == "v1_lite":
            match_path = Path(profile.get("hardware_match_file", ""))
            if not match_path.is_file():
                raise ValueError("Lite motion requires specific hardware/firmware match evidence")
            match = json.loads(match_path.read_text())
            if match.get("software_hardware_match_accepted") is not True or not profile.get("hardware_configuration_id") or match.get("configuration_id") != profile["hardware_configuration_id"]:
                raise ValueError("Lite candidate hardware/firmware match is unresolved")
            if not match.get("evidence_files") or any(not Path(item).is_file() for item in match["evidence_files"]):
                raise ValueError("Lite hardware match evidence missing")
        if not profile.get("publish_device_spatial") and profile.get("hardware_variant") != "v1_lite":
            raise ValueError("hardware motion requires calibrated device spatial publication")
        for key in ("geometry_config", "robot_description_file"):
            if not Path(profile.get(key, "")).is_file():
                raise ValueError("hardware motion requires explicit existing " + key)
        calibration = json.loads(Path(profile.get("calibration_file", "")).read_text())
        if calibration.get("physical_actuator_calibration_accepted") is not True:
            raise ValueError("hardware motion requires accepted actuator polarity/current-limit evidence")
    if type(profile.get("task_navigation_enabled",False)) is not bool:
        raise ValueError("task_navigation_enabled must be an explicit boolean")
    if profile.get("task_navigation_enabled"):
        if not profile["motion_enabled"]:
            raise ValueError("task navigation requires motion_enabled and physical calibration")
        for key in ("navigation_geometry_config", "lidar_timing_calibration_file", "navigation_bindings", "catalog_file"):
            if not Path(profile.get(key, "")).is_file():
                raise ValueError("task navigation requires explicit existing " + key)
    if profile.get("mcu_baud") != 921600 or ("lidar" in devices and profile.get("lidar_baud") != 115200):
        raise ValueError("V1 UART / A1 baud mismatch")
    for name in (item for item in devices if item != "camera"):
        path = profile.get(name + "_device", "")
        if not path.startswith("/dev/companionbot/") or ".." in Path(path).parts:
            raise ValueError("explicit stable device symlink required: " + name)
    for name in devices:
        serial = profile.get(name + "_usb_serial", "")
        if serial and not re.fullmatch(r"[A-Za-z0-9_-]{4,64}", serial):
            raise ValueError("invalid USB serial: " + name)
    if profile.get("publish_device_spatial"):
        uncertainty=profile.get("imu_source_uncertainty_s",-1)
        if not isinstance(uncertainty,(int,float)) or not math.isfinite(uncertainty) or not .001201 <= uncertainty < .002:
            raise ValueError("calibration requires measured IMU source uncertainty including DRDY/ODR/filter latency")
    # Lite finite body motion consumes real control-horizon MCU telemetry, not
    # navigation/TF. MPU6050 filter uncertainty must never be disguised to meet
    # the separate Full spatial-publication contract. Physical sensor/geometry
    # calibration is still required even when no spatial state is published.
    if profile.get("publish_device_spatial") or (profile.get("hardware_variant") == "v1_lite" and profile["motion_enabled"]):
        calibration = Path(profile.get("calibration_file", ""))
        if not profile.get("geometry_id") or not calibration.is_file():
            raise ValueError("spatial publication requires measured geometry and calibration evidence")
        data = json.loads(calibration.read_text())
        if data.get("physical_sensor_calibration_accepted") is not True or data.get("physical_geometry_calibration_accepted") is not True or not data.get("evidence_files"):
            raise ValueError("physical sensor calibration evidence is unavailable")
        geometry_path=Path(profile.get("geometry_config", ""))
        if not geometry_path.is_file() or json.loads(geometry_path.read_text()).get("geometry_id") != profile["geometry_id"] or data.get("geometry_id") != profile["geometry_id"]:
            raise ValueError("physical calibration and geometry identity must match profile")
        for evidence in data["evidence_files"]:
            if not Path(evidence).is_file():
                raise ValueError("missing calibration evidence: " + str(evidence))
    if profile.get("lidar_timing_calibration_file"):
        from companionbot_bringup.hardware_lidar import load_calibration as load_lidar
        load_lidar(profile["lidar_timing_calibration_file"],profile["lidar_usb_serial"])
    if profile.get("rgbd_timing_calibration_file"):
        from companionbot_bringup.hardware_rgbd import load_calibration
        boot = "linux-boot:" + Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        load_calibration(profile["rgbd_timing_calibration_file"], profile["camera_usb_serial"], boot)
    return profile


def preflight(profile, *, sys_root=Path("/sys"), check_platform=True, check_packages=True):
    devices = required_devices(profile)
    errors = []
    if check_platform:
        if platform.machine() not in ("aarch64", "arm64"):
            errors.append("native ARM64 Pi5 required; this host is " + platform.machine())
        model = sys_root / "firmware/devicetree/base/model"
        if not model.is_file() or "Raspberry Pi 5" not in model.read_text():
            errors.append("Raspberry Pi 5 device-tree identity unavailable")
        os_release = Path("/etc/os-release").read_text()
        if 'VERSION_ID="24.04"' not in os_release or 'ID=ubuntu' not in os_release:
            errors.append("Ubuntu 24.04 required")
        if os.environ.get("ROS_DISTRO") != "jazzy":
            errors.append("source ROS2 Jazzy before hardware startup")
    usb = sys_root / "bus/usb/devices"
    inventory = []
    for entry in sorted(usb.glob("*")):
        if not (entry / "serial").is_file():
            continue
        def read(key):
            path = entry / key
            return path.read_text().strip() if path.is_file() else ""
        inventory.append({"serial": read("serial"), "vendor": read("idVendor"),
                          "product": read("idProduct"), "speed": read("speed"), "sysfs": str(entry.resolve())})
    for name in devices:
        serial = profile.get(name + "_usb_serial", "")
        matches = [item for item in inventory if item["serial"] == serial] if serial else []
        if len(matches) != 1:
            errors.append(name + ": configure one actual attached USB serial; no implicit selection")
        if name == "camera" and len(matches) == 1:
            camera = matches[0]
            if camera["vendor"] != profile["camera_usb_vendor"] or camera["product"] != profile["camera_usb_product"]:
                errors.append("camera USB VID/PID is not D435")
            if not camera["speed"] or float(camera["speed"]) < 5000:
                errors.append("D435 SuperSpeed USB connection required")
        if name != "camera":
            path = Path(profile[name + "_device"])
            if not path.is_symlink() or not path.exists() or not stat.S_ISCHR(path.stat().st_mode):
                errors.append(name + ": missing stable character-device symlink " + str(path))
            elif not os.access(path, os.R_OK | os.W_OK):
                errors.append(name + ": serial permissions denied")
            elif len(matches) == 1:
                # Ensure symlink did not point at a different, same-chip adapter.
                target = path.resolve().name
                tty = sys_root / "class/tty" / target / "device"
                if not tty.exists() or matches[0]["sysfs"] not in [str(parent) for parent in tty.resolve().parents]:
                    errors.append(name + ": symlink USB ancestry does not match configured serial")
    if check_packages:
        from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
        packages = ("companionbot_control",) if devices == ("mcu",) else ("companionbot_control", "realsense2_camera", "realsense2_camera_msgs", "sllidar_ros2")
        for package in packages:
            try:
                share=Path(get_package_share_directory(package))
                expected={"realsense2_camera":"4.56.4","realsense2_camera_msgs":"4.56.4","sllidar_ros2":"1.0.1"}.get(package)
                if expected and ET.parse(share/'package.xml').getroot().findtext('version') != expected:
                    errors.append("driver package version differs from reviewed lock: " + package)
            except PackageNotFoundError:
                errors.append("missing ROS package: " + package)
    return {"schema_version": 1, "passed": not errors, "errors": errors,
            "required_devices": list(devices), "hardware_variant": profile.get("hardware_variant", "v1_full"),
            "usb_inventory": inventory, "state":"DISARMED", "requested_motion_enabled":profile["motion_enabled"],
            "task_navigation_enabled":profile.get("task_navigation_enabled",False), "motion_enabled": False,
            "hardware_verified": False, "physical_disarm_confirmed": False, "source_time_qualified": False}


def udev_rules(profile):
    devices = required_devices(profile)
    lines = ["# Generated from observed serials. No wildcard adapter selection."]
    for name in (item for item in devices if item != "camera"):
        serial = profile.get(name + "_usb_serial", "")
        if not re.fullmatch(r"[A-Za-z0-9_-]{4,64}", serial):
            raise ValueError("populate actual serial before generating udev rules: " + name)
        lines.append('SUBSYSTEM=="tty", ATTRS{serial}=="' + serial + '", GROUP="dialout", MODE="0660", SYMLINK+="companionbot/' + name + '"')
    if "camera" not in devices:
        return "\n".join(lines) + "\n"
    serial = profile.get("camera_usb_serial", "")
    if not re.fullmatch(r"[A-Za-z0-9_-]{4,64}", serial):
        raise ValueError("populate actual serial before generating udev rules: camera")
    lines.append('SUBSYSTEM=="usb", ATTR{idVendor}=="8086", ATTR{idProduct}=="0b07", ATTR{serial}=="' + serial + '", GROUP="video", MODE="0660"')
    return "\n".join(lines) + "\n"


def load_operator_motion(path):
    """A finite explicit operator request, never perception or navigation health."""
    motion = json.loads(Path(path).read_text())
    if set(motion) != {"duration_s", "linear_m_s", "yaw_rad_s"}:
        raise ValueError("operator motion requires exactly duration_s, linear_m_s, yaw_rad_s")
    if any(isinstance(value, bool) or not isinstance(value, (int,float)) or not math.isfinite(value) for value in motion.values()):
        raise ValueError("operator motion values must be finite numbers")
    if not 0 < motion["duration_s"] <= 5 or not 0 <= motion["linear_m_s"] <= .10 or not abs(motion["yaw_rad_s"]) <= .20:
        raise ValueError("operator motion exceeds 5s / 0.10m/s / 0.20rad/s envelope")
    return motion


def run_profile(args, root):
    profile_path = Path(args.hardware_config).resolve()
    profile = load_profile(profile_path)
    motion_file = getattr(args, "hardware_motion_file", None)
    motion = load_operator_motion(motion_file) if motion_file else None
    motion_source = Path(motion_file).read_bytes() if motion_file else None
    if motion and (profile.get("hardware_variant") != "v1_lite" or not profile["motion_enabled"] or profile.get("task_navigation_enabled")):
        raise ValueError("operator motion requires a calibrated, motion-enabled V1-Lite profile")
    output = args.output_dir
    output.mkdir(parents=True, exist_ok=True)
    result = preflight(profile)
    (output / "hardware_preflight.json").write_text(json.dumps(result, indent=2))
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)
    if not result["passed"]:
        raise SystemExit(2)
    if args.hardware_preflight_only:
        return
    from companionbot_follow import _native_runtime as native
    from companionbot_control._hardware_runtime import HardwareMotionRuntime
    from companionbot_contracts.navigation_map import load_map_binding
    nav_enabled=profile.get("task_navigation_enabled",False)
    if (args.navigation_mode == "nav2") != nav_enabled:
        raise ValueError("--navigation-mode nav2 must match task_navigation_enabled in the hardware profile")
    binding = load_map_binding(profile["navigation_bindings"]) if nav_enabled else {"map_id":"unlocalized","map_version":"unavailable"}
    authority = native.MotionAuthority(binding["map_id"],binding["map_version"], .10 if motion else .25, .20 if motion else .5)
    ingress = native.NavigationIngressRuntime(authority,str(output),"/controller_server",False) if nav_enabled else None
    runtime = HardwareMotionRuntime(authority,native.ProducerConfig(),profile["motion_enabled"])
    env = dict(os.environ, ROS_LOG_DIR=str(output / "ros_logs"))
    process = subprocess.Popen(["ros2", "launch", "companionbot_bringup", "hardware.launch.py",
                                "profile_file:=" + str(profile_path)], cwd=root, env=env, start_new_session=True)
    started = time.monotonic()
    state = {"profile": "hardware", "state": "DISARMED", "hardware_execution_ready": False,
             "motion_enabled":profile["motion_enabled"],"task_navigation_enabled":nav_enabled,
             "source_time_qualified": False,
             "blockers": ["physical device calibration and local arm must be observed"]}
    manifest = output / "hardware_runtime.json"
    manifest.write_text(json.dumps(state, indent=2))
    stop = threading.Event()
    previous_sigterm = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    def health():
        if ingress: ingress.check_health()
        runtime.check_health()
        if process.poll() is not None:
            raise RuntimeError("required hardware graph ended")
        current=preflight(profile,check_packages=False)
        if not current["passed"]:
            raise RuntimeError("hardware device unavailable: "+"; ".join(current["errors"]))
    operator_started = None
    operator_sequence = 0
    operator_stopped = False
    operator_id = "operator:" + str(os.getpid()) + ":" + str(time.monotonic_ns())
    def operator_tick():
        nonlocal operator_started, operator_sequence, operator_stopped
        if not motion or operator_stopped:
            return
        if not Path(motion_file).is_file() or Path(motion_file).read_bytes() != motion_source:
            authority.stop("operator_source_removed_or_changed", time.monotonic(), True)
            raise RuntimeError("operator motion source removed or changed")
        receipt = time.monotonic()
        source = time.time()  # ROS system clock in this use_sim_time=false graph.
        authority.update_health(True, "finite_local_operator_session", receipt)
        current = json.loads(runtime.report_json())
        if current["unavailable"]:
            if time.monotonic()-started > 10:
                raise RuntimeError("operator motion readiness timeout: " + current["unavailable"])
            return
        if operator_started is None:
            operator_sequence += 1
            answer = authority.control(operator_id, operator_id, operator_sequence, "ACQUIRE", .5,
                binding["map_id"], binding["map_version"], source, receipt)
            if not answer["accepted"]:
                if receipt-started > 10:
                    raise RuntimeError("operator task rejected: " + answer["reason"])
                return
            operator_started = receipt
        elapsed = receipt-operator_started
        if elapsed >= motion["duration_s"]:
            authority.stop("finite_operator_request_ended", receipt, True)
            operator_stopped = True
            return
        operator_sequence += 1
        answer = authority.control(operator_id, operator_id, operator_sequence, "RENEW", .5,
            binding["map_id"], binding["map_version"], source, receipt)
        if not answer["accepted"]:
            raise RuntimeError("operator lease lost: " + answer["reason"])
        if not authority.receive_cmd(motion["linear_m_s"], motion["yaw_rad_s"], source, source, receipt, "local_operator:finite_file"):
            raise RuntimeError("operator command rejected")
    try:
        if ingress: ingress.start()
        runtime.start()
        if args.navigation_mode == "nav2":
            from companionbot_behavior.runtime.session import run_cli
            args.navigation_bindings=Path(profile["navigation_bindings"])
            args.catalog_file=Path(profile["catalog_file"])
            args.platform_health_check=health
            run_cli(args)
            return
        while process.poll() is None and not stop.is_set():
            if args.exit_after and time.monotonic()-started >= args.exit_after:
                break
            if ingress: ingress.check_health()
            runtime.check_health()
            operator_tick()
            current = preflight(profile, check_packages=False)
            if not current["passed"]:
                state.update(state="ERROR", errors=current["errors"])
                raise RuntimeError("hardware device disconnected; required graph shutting down")
            time.sleep(.05 if motion else .25)
        if process.poll() not in (None, 0):
            state.update(state="ERROR", returncode=process.returncode)
            raise RuntimeError("required hardware graph failed")
    except KeyboardInterrupt:
        pass
    except Exception as error:
        state.update(state="ERROR", errors=[str(error)], error_type=type(error).__name__)
        raise
    finally:
        if ingress: ingress.close()
        runtime.close()
        state["motion_runtime"]=json.loads(runtime.report_json())
        state["physical_disarm_confirmed"]=False
        state["last_observed_mcu_safety_state_code"]=state["motion_runtime"].get("last_observed_mcu_safety_state_code")
        state["last_observed_mcu_status_flags"]=state["motion_runtime"].get("last_observed_mcu_status_flags")
        state["authority"]=authority.snapshot(True)
        state["operator_request_window_ended"]=operator_stopped if motion else None
        signal.signal(signal.SIGTERM, previous_sigterm)
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    process.wait()
        state.setdefault("errors", [])
        if state["state"] != "ERROR":
            state["state"] = "CLOSED"
        manifest.write_text(json.dumps(state, indent=2))
