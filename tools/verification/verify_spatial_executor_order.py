"""Three finite real-DDS tests of the unchanged reader's executor ordering.

The injected executor wait is test-only. Passing/triggering this mechanism is
not retrospective proof of the historical Nav2 timeout's cause.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build(output):
    build_dir = ROOT / "ros2_ws/build/companionbot_control"
    fixture_dir = output / "fixture_build"
    fixture_dir.mkdir()
    saved = fixture_dir / "spatial_state_node_saved.cpp"
    source = ROOT / "ros2_ws/src/companionbot_control/src/spatial_state_node.cpp"
    saved.write_bytes(source.read_bytes())
    fixture = ROOT / "tools/verification/verify_spatial_executor_order.cpp"
    (fixture_dir / fixture.name).write_bytes(fixture.read_bytes())
    # Concatenation keeps the saved production translation unit's anonymous
    # trace types local to one TU. Including a .cpp as a header triggers GCC's
    # subobject-linkage ODR diagnostic; do not weaken production warning flags.
    assembled = fixture_dir / "assembled.cpp"
    assembled.write_text(fixture.read_text().replace(
        "#include COMPANIONBOT_SPATIAL_NODE_SOURCE", saved.read_text()))
    commands = json.loads((build_dir / "compile_commands.json").read_text())
    original = next(x for x in commands if x["file"] == str(source))
    compile_argv = shlex.split(original["command"])
    compile_argv[compile_argv.index("-o") + 1] = str(fixture_dir / "fixture.o")
    compile_argv[compile_argv.index("-c") + 1] = str(assembled)
    link_argv = shlex.split((build_dir / "CMakeFiles/spatial_state.dir/link.txt").read_text())
    link_argv[link_argv.index("CMakeFiles/spatial_state.dir/src/spatial_state_node.cpp.o")] = str(fixture_dir / "fixture.o")
    executable = fixture_dir / "spatial_executor_order"
    link_argv[link_argv.index("-o") + 1] = str(executable)
    for name, argv in (("compile", compile_argv), ("link", link_argv)):
        with (fixture_dir / (name + ".txt")).open("w") as handle:
            subprocess.run(argv, cwd=build_dir, stdout=handle, stderr=subprocess.STDOUT, check=True, timeout=120)
    manifest = dict(source=str(source), saved_source_sha256=sha(saved),
                    fixture_source_sha256=sha(fixture), executable_sha256=sha(executable),
                    compile_argv=compile_argv, link_argv=link_argv,
                    production_ELF_untouched=True)
    (fixture_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return executable, manifest


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output-dir", type=Path, required=True)
    cli.add_argument("--domain-id", type=int, default=137)
    args = cli.parse_args()
    if Path(sys.executable).absolute() != ROOT / ".venv/bin/python":
        raise SystemExit("Use the project .venv/bin/python")
    output = args.output_dir.resolve()
    if not output.is_relative_to(ROOT / "models/minisegway/spatial_runtime_integrity/results"):
        raise SystemExit("Output must remain in this engineering project's results")
    output.mkdir(parents=True, exist_ok=False)
    (output / "driver_as_run.py").write_bytes(Path(__file__).read_bytes())
    try:
        executable, manifest = build(output)
    except BaseException as error:
        (output / "build_failure.json").write_text(json.dumps(dict(
            stage="build", cases_executed=0, error=repr(error)), indent=2) + "\n")
        raise
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOG_DIR=str(output / "ros_logs"))
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from companionbot_interfaces.msg import BalanceState
    from verify_spatial_protocol import stamp, state
    rclpy.init()
    node = Node("spatial_executor_order_fixture")
    publisher = node.create_publisher(BalanceState, "/companionbot/state/balance", qos_profile_sensor_data)
    clock = node.create_publisher(Clock, "/clock", 10)
    diagnostics = []
    odometry = []
    node.create_subscription(DiagnosticArray, "/companionbot/diagnostics", diagnostics.append, 10)
    node.create_subscription(Odometry, "/companionbot/odom", odometry.append, qos_profile_sensor_data)
    result = dict(scope="unchanged production reader in test-only bounded executor-order fixture",
                  retrospective_historical_cause_proven=False, build_manifest=manifest,
                  driver_as_run_sha256=sha(output / "driver_as_run.py"),
                  contract_ns=120000000, stall_fault_ns=150000000, cases=[], passed=False)
    try:
        for mode in ("no_stall", "pause_clock", "advance_clock"):
            case = output / mode
            case.mkdir()
            diagnostics.clear()
            odometry.clear()
            sends = []
            log_path = case / "reader.txt"
            with log_path.open("w") as log:
                process = subprocess.Popen([str(executable), mode, str(case / "reader_summary.json"),
                    "--ros-args", "-p", "use_sim_time:=true", "-p", "expected_source_id:=fixture:spatial"],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    # Observe this reader's actual /clock through existing PID
                    # diagnostics; graph discovery alone is insufficient.
                    deadline = time.monotonic() + 5
                    next_clock = 0.
                    while time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=.005)
                        now = time.monotonic()
                        if now >= next_clock and publisher.get_subscription_count():
                            clock.publish(Clock(clock=stamp(.02)))
                            next_clock = now + .05
                        if any(m.header.stamp.sec == 0 and m.header.stamp.nanosec == 20000000 and
                               any(s.hardware_id == "host-process:" + str(process.pid) for s in m.status)
                               for m in diagnostics):
                            break
                        if process.poll() is not None:
                            raise RuntimeError("reader_exited_before_clock_ready")
                    else:
                        raise TimeoutError("reader_clock_readiness_deadline")
                    next_send = time.monotonic()
                    sequence = 0
                    pending_exit = None
                    deadline = time.monotonic() + 3
                    while time.monotonic() < deadline and process.poll() is None:
                        rclpy.spin_once(node, timeout_sec=.001)
                        text = log_path.read_text()
                        pause = mode == "pause_clock" and '"event":"stall_enter"' in text and '"event":"stall_exit"' not in text
                        if pause:
                            next_send = time.monotonic() + .02
                            continue
                        now = time.monotonic()
                        if sequence < 50 and now >= next_send:
                            sequence += 1
                            source = sequence * .02
                            message = state(source, sequence * 10, "executor-" + mode)
                            before = time.monotonic_ns()
                            clock.publish(Clock(clock=message.header.stamp))
                            publisher.publish(message)
                            sends.append(dict(sequence=message.meta.sequence, source_ns=round(source * 1e9),
                                              publish_begin_ns=before, publish_end_ns=time.monotonic_ns()))
                            next_send = now + .02
                        if sequence == 50:
                            if pending_exit is None:
                                pending_exit = now + .1
                            elif now >= pending_exit:
                                break
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGINT)
                    process.wait(timeout=8)
            (case / "sent.jsonl").write_text("".join(json.dumps(x) + "\n" for x in sends))
            reader = json.loads((case / "reader_summary.json").read_text())
            raw_log = log_path.read_text()
            summaries = [json.loads(x) for x in re.findall(r"spatial_reader_summary (\{[^\n]+\})", raw_log)]
            reader["production_summary"] = summaries
            headers = [m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec for m in odometry]
            reader["probe_odom_headers_ns"] = headers
            reader["sent_count"] = len(sends)
            reader["publisher_source_max_gap_ns"] = max((b["source_ns"] - a["source_ns"] for a,b in zip(sends,sends[1:])), default=None)
            reader["process_returncode"] = process.returncode
            expected = mode == "advance_clock"
            reader["mechanism_expected"] = expected
            reader["passed"] = (reader["reader_failed"] == expected and
                (reader["error"] == "spatial_source_timeout_while_clock_advances" if expected else not reader["error"]) and
                len(summaries) == 1 and summaries[0]["rejected"] == 0 and reader["publisher_source_max_gap_ns"] == 20000000)
            result["cases"].append(reader)
            (case / "evaluation.json").write_text(json.dumps(reader, indent=2) + "\n")
            print(json.dumps(dict(case=mode, passed=reader["passed"], reader_error=reader["error"])), flush=True)
            # Let old graph endpoints disappear; this is not a retry or startup
            # timing substitute. The next reader uses actual PID readiness.
            end = time.monotonic() + 1
            while time.monotonic() < end and publisher.get_subscription_count():
                rclpy.spin_once(node, timeout_sec=.01)
        result["passed"] = len(result["cases"]) == 3 and all(x["passed"] for x in result["cases"])
    except BaseException as error:
        result["error"] = repr(error)
        raise
    finally:
        (output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
