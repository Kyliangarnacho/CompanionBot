"""Finite serial spatial/Nav2/RGB-D stability characterization; no motion lease.

Reuse the original SHADOW composition and unchanged sensor/geometry settings.
Keep every failure and stop the batch on its first failed contract. A passing
batch cannot resolve an unexplained historical failure or certify realtime.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[2]
PYTHON = ROOT / ".venv/bin/python"
RESULTS = ROOT / "models/minisegway/spatial_runtime_integrity/results"


def fixed_inputs():
    paths = [p for p in (ROOT / "ros2_ws/src").rglob("*")
             if p.is_file() and p.suffix in {".py", ".cpp", ".c", ".hpp", ".h", ".yaml", ".json", ".xml", ".msg"}
             and "__pycache__" not in p.parts]
    paths += list((ROOT / "models/minisegway/rgbd_foundation/config").glob("*"))
    paths += [ROOT / "tools/verification/verify_social_shadow.py", Path(__file__), ROOT / "yolo26n.pt",
              ROOT / "scripts/env.sh", ROOT / "scripts/build_ros.sh",
              ROOT / "models/minisegway/mini_segway.xml",
              ROOT / "models/minisegway/retail_navigation/results/session_20261022/maps/bookstore_bindings.json"]
    for package in ("companionbot_simulation", "companionbot_control", "companionbot_follow"):
        paths += list((ROOT / "ros2_ws/install" / package).rglob("*native*.so"))
    for package, relative in [
        ("companionbot_control", "lib/companionbot_control/spatial_state"),
        ("companionbot_control", "lib/libcompanionbot_spatial.so"),
        ("companionbot_control", "lib/libcompanionbot_core.so"),
        ("companionbot_perception", "lib/companionbot_perception/person_observation"),
        ("companionbot_perception", "lib/companionbot_perception/person_observation_recorder"),
        ("companionbot_perception", "lib/libcompanionbot_person_geometry.so"),
        ("companionbot_social_navigation", "lib/libcompanionbot_social_layer.so"),
    ]:
        p = ROOT / "ros2_ws/install" / package / relative
        if not p.is_file():
            raise RuntimeError("required installed runtime missing: " + str(p))
        paths.append(p)
    for package in ("companionbot_simulation", "companionbot_follow"):
        if not any((ROOT / "ros2_ws/install" / package).rglob("*native*.so")):
            raise RuntimeError("required installed native extension missing: " + package)
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(set(paths)) if p.is_file()}


def clean_graph(environment):
    code = '''import json,time,rclpy
from rclpy.node import Node
rclpy.init();node=Node('spatial_integrity_clean_graph_probe')
end=time.monotonic()+1.5
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
topics=['/clock','/tf','/tf_static','/companionbot/state/balance','/companionbot/rgbd/persons']
publishers={p:node.count_publishers(p) for p in topics}
names=node.get_node_names_and_namespaces()
runtime_names={'spatial_sim','spatial_state','tf_authority','robot_state_publisher',
 'rgbd_detector','person_observation','person_observation_recorder','social_shadow_acceptance',
 'map_server','amcl','planner_server','controller_server','bt_navigator',
 'navigation_lifecycle','navigation_ingress'}
leftover_nodes=[(name,namespace) for name,namespace in names if name in runtime_names]
print(json.dumps(dict(nodes=names,publishers=publishers,leftover_runtime_nodes=leftover_nodes)))
node.destroy_node();rclpy.shutdown()
raise SystemExit(1 if any(publishers.values()) or leftover_nodes else 0)
'''
    probe = subprocess.run([str(PYTHON), "-c", code], cwd=ROOT, env=environment,
                           capture_output=True, text=True, timeout=15)
    if probe.returncode:
        raise RuntimeError("graph not clean: " + probe.stdout + probe.stderr)
    return json.loads(probe.stdout.strip().splitlines()[-1])


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output-dir", type=Path, required=True)
    cli.add_argument("--short-runs", type=int, default=10)
    cli.add_argument("--long-runs", type=int, default=2)
    cli.add_argument("--trace", action="store_true")
    cli.add_argument("--domain-id", type=int, default=96)
    args = cli.parse_args()
    if Path(sys.executable).absolute() != PYTHON:
        cli.error("use the project .venv/bin/python")
    if not (0 <= args.short_runs <= 10 and 0 <= args.long_runs <= 2 and args.short_runs + args.long_runs):
        cli.error("finite budget: 0..10 short and 0..2 long runs")
    if not args.trace:
        cli.error("this audit campaign requires --trace to verify actual reader window and retention")
    out = args.output_dir.resolve()
    if not out.is_relative_to(RESULTS):
        cli.error("use this project's results directory")
    out.mkdir(parents=True, exist_ok=False)
    frozen = fixed_inputs()
    schedule = [60] * args.short_runs + [180] * args.long_runs
    result = dict(passed=False, scope="stationary original Nav2 + RGB-D + YOLO/ByteTrack + SHADOW; no motion lease",
                  original_120ms_contract=True, social_motion_qualified=False,
                  trace_enabled=args.trace, fixed_inputs_sha256=frozen,
                  historical_failures_resolved_by_batch=False,
                  full_recommended_campaign=args.short_runs == 10 and args.long_runs == 2,
                  scheduled_source_windows_s=schedule, runs=[])
    environment = os.environ.copy()
    environment.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOG_DIR=str(out / "probe_ros_logs"),
                       ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET")
    summary_file = out / "summary.json"
    try:
        for index, duration in enumerate(schedule, 1):
            if fixed_inputs() != frozen:
                raise RuntimeError("fixed source/config/installed software changed; stop rather than mix versions")
            run = out / f"run_{index:02d}_{duration}s"
            trace = run / "timing_trace"
            if args.trace:
                environment["COMPANIONBOT_SPATIAL_TRACE_DIR"] = str(trace)
            else:
                environment.pop("COMPANIONBOT_SPATIAL_TRACE_DIR", None)
            argv = [str(PYTHON), str(ROOT / "tools/verification/verify_social_shadow.py"),
                    "--mode", "SHADOW", "--duration", str(duration),
                    "--domain-id", str(args.domain_id), "--output-dir", str(run)]
            row = dict(index=index, duration_s=duration, argv=argv, started_host_ns=time.monotonic_ns(), passed=False)
            row["clean_graph_before"] = clean_graph(environment)
            result["runs"].append(row)
            summary_file.write_text(json.dumps(result, indent=2) + "\n")
            print(json.dumps(dict(event="start", index=index, duration_s=duration)), flush=True)
            with (out / f"driver_{index:02d}.txt").open("x") as log:
                proc = subprocess.Popen(argv, cwd=ROOT, env=environment, stdout=log,
                                        stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    row["returncode"] = proc.wait(timeout=max(180, duration * 4 + 60))
                except subprocess.TimeoutExpired:
                    row["timeout"] = True
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        row["returncode"] = proc.wait(timeout=25)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGTERM)
                        row["returncode"] = proc.wait(timeout=10)
            row["elapsed_wall_s"] = (time.monotonic_ns() - row["started_host_ns"]) * 1e-9
            log_text = (run / "simulation.txt").read_text() if (run / "simulation.txt").exists() else ""
            readers = [json.loads(s) for s in re.findall(r"spatial_reader_summary (\{[^\n]+\})", log_text)]
            runtime = json.loads((run / "simulation/runtime.json").read_text()) if (run / "simulation/runtime.json").exists() else {}
            pipeline = json.loads((run / "summary.json").read_text()) if (run / "summary.json").exists() else {}
            row["reader"] = readers
            row["clean_graph_after"] = clean_graph(environment)
            authority_path = run / "simulation/navigation_authority.json"
            authority = json.loads(authority_path.read_text()) if authority_path.exists() else {}
            events = authority.get("events")
            grants = [e for e in events or [] if e.get("event") == "navigation_authority_acquired"]
            navigation = runtime.get("navigation") or {}
            ingress = runtime.get("navigation_ingress") or {}
            source_path = run / "simulation/sensorized_state.jsonl"
            source = [json.loads(line) for line in source_path.read_text().splitlines()] if source_path.exists() else []
            source_ns = [round(s["time_s"] * 1000000000) for s in source]
            row["source_history"] = dict(samples=len(source), first_ns=source_ns[0] if source_ns else None,
                last_ns=source_ns[-1] if source_ns else None,
                maximum_gap_ns=max((b-a for a,b in zip(source_ns, source_ns[1:])), default=None))
            trace_headers, trace_retention, reader_metas = [], [], []
            for path in sorted(trace.glob("*.jsonl")):
                with path.open() as stream:
                    metadata = json.loads(next(stream))
                    if path.name.startswith("reader_"):
                        reader_metas.append(metadata)
                        trace_retention.append(metadata["overwritten"] == 0)
                        trace_headers += [r["header_ns"] for r in map(json.loads, stream) if r["event"] == 1]
                    elif path.name.startswith("producer_"):
                        trace_retention += [t["overwritten"] == 0 for t in metadata["threads"].values()]
            row["reader_window"] = dict(samples=len(trace_headers), first_ns=trace_headers[0] if trace_headers else None,
                last_ns=trace_headers[-1] if trace_headers else None, metadata=reader_metas,
                trace_retention_complete=bool(trace_retention) and all(trace_retention))
            row["motion_authority_evidence"] = dict(path=str(authority_path),
                authority_epoch=authority.get("authority_epoch"), events_overwritten=authority.get("events_overwritten"),
                retained_events=authority.get("retained_events"), acquired_events=grants,
                commands_received=ingress.get("commands_received"), controls_received=ingress.get("controls_received"))
            row["checks"] = dict(
                process_exit=row["returncode"] == 0 and not row.get("timeout", False),
                pipeline=pipeline.get("passed", False),
                reader_closed=len(readers) == 1 and readers[0]["state"] == "CLOSED" and readers[0]["rejected"] == 0
                    and readers[0]["accepted"] > 0 and readers[0]["callbacks"] == readers[0]["accepted"],
                source_gap=len(readers) == 1 and readers[0]["max_accepted_gap_ns"] <= 120000000,
                full_control_window=runtime.get("control_samples") == duration * 500,
                full_source_window=len(source) == duration * 50 and source_ns[0] == 20000000
                    and source_ns[-1] == duration * 1000000000
                    and all(b-a == 20000000 for a,b in zip(source_ns, source_ns[1:])),
                full_reader_window=len(reader_metas) == 1 and bool(trace_headers) and bool(source_ns)
                    and trace_headers[0] == source_ns[0] and trace_headers[-1] == source_ns[-1],
                complete_trace=bool(trace_retention) and all(trace_retention),
                frozen_timing=runtime.get("physics_dt_s") == .001 and runtime.get("controller_dt_s") == .002,
                runtime_closed=runtime.get("state") == "CLOSED" and not runtime.get("error") and not runtime.get("cleanup_errors"),
                no_motion=pipeline.get("motion_lease_requested") is False and navigation.get("authorized") is False
                    and navigation.get("task_id") is None and authority.get("authorized") is False
                    and authority.get("authority_epoch") == 0 and authority.get("events_overwritten") == 0
                    and isinstance(events,list) and authority.get("retained_events") == len(events) and not grants
                    and ingress.get("commands_received") == 0 and ingress.get("controls_received") == 0,
                no_tf_conflict="tf_multiple_authorities" not in log_text and "tf_parent_conflict" not in log_text,
                fixed_software=fixed_inputs() == frozen,
            )
            row["passed"] = all(row["checks"].values())
            summary_file.write_text(json.dumps(result, indent=2) + "\n")
            print(json.dumps(row), flush=True)
            if not row["passed"]:
                raise RuntimeError("contract failure; batch stopped, every result retained")
        result["passed"] = len(result["runs"]) == len(schedule) and all(r["passed"] for r in result["runs"])
    except BaseException as error:
        result["error"] = repr(error)
        raise
    finally:
        summary_file.write_text(json.dumps(result, indent=2) + "\n")
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
