#!/usr/bin/env python3
"""Run the phase-six Mid-360 oracle and installed-node acceptance.

Interface: the caller supplies installed executables, the source bag root,
its committed content manifest, and a new output directory. Three repetitions
run both the public-core oracle and installed node at 1.0x under CycloneDDS and
the frozen CPU affinity.

Boundary: this tool only starts owned child processes and writes beneath the
new output directory. It never reindexes, repairs, converts, opens SQLite,
changes source permissions, modifies host tuning, or writes inside the bag.
Every target run is bracketed by a complete path/size/SHA-256 snapshot, and
the live rosbag database descriptor must be O_RDONLY.
"""

import argparse
import hashlib
import json
import math
import os
import re
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path


EXPECTED_LIDAR = 874
EXPECTED_IMU = 17479
EXPECTED_RESULTS = 871
EXPECTED_PCD_SEGMENTS = 18
EXPECTED_PCD_POINTS = 2620696
RSS_P99_LIMIT_KIB = 131072
PSS_P99_LIMIT_KIB = 122880
RSS_ABSOLUTE_LIMIT_KIB = 147456
PSS_ABSOLUTE_LIMIT_KIB = 139264
MAP_LOG_PATTERN = re.compile(
    r"reason=map_statistics .*metrics=\[([^]]+)\]")


def parse_arguments():
    """Parse exact executables, immutable input, output, and run controls."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--node", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--oracle", type=Path, required=True)
    parser.add_argument("--observer", type=Path, required=True)
    parser.add_argument("--monitor", type=Path, required=True)
    parser.add_argument("--bag-root", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--cpu-affinity", default="0-15")
    parser.add_argument("--domain-base", type=int, default=170)
    return parser.parse_args()


def require(condition, message):
    """Raise one stable acceptance failure when a contract differs."""
    if not condition:
        raise RuntimeError(message)


def sha256_file(path):
    """Hash one regular file through a read-only binary stream."""
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(8 * 1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_manifest(path):
    """Load the committed relative-path, size, and SHA-256 bag contract."""
    entries = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        relative, size, digest = line.split("\t")
        require(relative not in entries, "bag manifest contains a duplicate path")
        entries[relative] = {"size": int(size), "sha256": digest}
    require(entries, "bag manifest is empty")
    return entries


def source_snapshot(root, manifest):
    """Return and validate the complete immutable source directory snapshot."""
    require(root.is_dir(), "Mid-360 source root is missing")
    entries = [{
        "path": ".", "type": "directory",
        "mode": oct(root.stat().st_mode & 0o777),
    }]
    regular_files = {}
    for path in sorted(root.rglob("*"), key=lambda item: item.as_posix()):
        relative = path.relative_to(root).as_posix()
        status = path.lstat()
        mode = status.st_mode & 0o777
        if path.is_symlink():
            raise RuntimeError(f"bag source contains a symlink: {relative}")
        if path.is_dir():
            require(mode & 0o222 == 0,
                    f"bag source directory is writable: {relative}")
            entries.append({
                "path": relative, "type": "directory", "mode": oct(mode),
            })
        elif path.is_file():
            require(mode & 0o222 == 0,
                    f"bag source file is writable: {relative}")
            regular_files[relative] = {
                "size": status.st_size, "sha256": sha256_file(path),
            }
            entries.append({
                "path": relative, "type": "file", "mode": oct(mode),
                **regular_files[relative],
            })
        else:
            raise RuntimeError(f"unsupported bag source entry: {relative}")
    require(root.stat().st_mode & 0o222 == 0, "bag source root is writable")
    require(regular_files == manifest,
            "bag source paths, sizes, or SHA-256 differ from the manifest")
    return entries


def write_json(path, value):
    """Write one deterministic machine-readable evidence object."""
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n",
                    encoding="utf-8")


def wait_for_path(process, path, timeout_seconds, purpose):
    """Wait for one child-owned marker while detecting early process exit."""
    deadline = time.monotonic() + timeout_seconds
    while time.monotonic() < deadline:
        require(process.poll() is None, f"{purpose} exited before readiness")
        if path.is_file():
            return
        time.sleep(0.05)
    raise RuntimeError(f"{purpose} did not become ready")


def wait_for_log(process, path, marker, timeout_seconds):
    """Wait for one flushed installed-node log marker."""
    deadline = time.monotonic() + timeout_seconds
    while time.monotonic() < deadline:
        require(process.poll() is None,
                "installed node exited before startup completed")
        if path.is_file() and marker in path.read_text(
                encoding="utf-8", errors="replace"):
            return
        time.sleep(0.05)
    raise RuntimeError(f"installed node log lacks startup marker {marker}")


def stop_process(process, timeout_seconds=20):
    """Interrupt and reap one owned child, killing only after a timeout."""
    if process is None:
        return None
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            return process.wait(timeout=timeout_seconds)
        except subprocess.TimeoutExpired:
            process.kill()
            return process.wait(timeout=5)
    return process.returncode


def start_monitor(args, target, run_directory, environment):
    """Attach the PID+starttime monitor before any bag input is published."""
    monitor_log = (run_directory / "monitor.log").open("w", encoding="utf-8")
    process = subprocess.Popen([
        sys.executable, str(args.monitor), "--pid", str(target.pid),
        "--samples-jsonl", str(run_directory / "samples.jsonl"),
        "--summary-json", str(run_directory / "monitor_summary.json"),
        "--sample-period-ms", "200", "--warmup-samples", "0",
        "--window-seconds", "30", "--step-seconds", "5",
        "--max-samples", "4096",
    ], env=environment, stdout=subprocess.DEVNULL, stderr=monitor_log)
    time.sleep(0.3)
    require(process.poll() is None, "memory monitor exited before bag input")
    return process, monitor_log


def process_descendants(root_pid):
    """Return the currently live process subtree rooted at one owned PID."""
    parents = {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            text = (entry / "stat").read_text(encoding="utf-8")
            closing = text.rfind(")")
            fields = text[closing + 2:].split()
            parents[int(entry.name)] = int(fields[1])
        except (OSError, ValueError, IndexError):
            continue
    descendants = {root_pid}
    changed = True
    while changed:
        changed = False
        for pid, parent in parents.items():
            if parent in descendants and pid not in descendants:
                descendants.add(pid)
                changed = True
    return descendants


def open_source_descriptors(root_pid, source_root):
    """List source descriptors and require read-only access mode for each."""
    descriptors = []
    source_prefix = str(source_root.resolve()) + os.sep
    for pid in sorted(process_descendants(root_pid)):
        descriptor_root = Path("/proc") / str(pid) / "fd"
        try:
            descriptor_paths = list(descriptor_root.iterdir())
        except OSError:
            continue
        for descriptor in descriptor_paths:
            try:
                target = str(descriptor.resolve())
                if not target.startswith(source_prefix):
                    continue
                info = (descriptor_root.parent / "fdinfo" /
                        descriptor.name).read_text(encoding="utf-8")
                flags_line = next(line for line in info.splitlines()
                                  if line.startswith("flags:"))
                flags_text = flags_line.split()[1]
                flags = int(flags_text, 8)
                require(flags & os.O_ACCMODE == os.O_RDONLY,
                        f"rosbag source descriptor is not O_RDONLY: {target}")
                descriptors.append({
                    "pid": pid, "fd": int(descriptor.name),
                    "path": target, "flags_octal": flags_text,
                })
            except (OSError, StopIteration, ValueError):
                continue
    return descriptors


def wait_for_readonly_database(bag_process, source_root, timeout_seconds=15):
    """Prove the live rosbag SQLite descriptor uses O_RDONLY."""
    deadline = time.monotonic() + timeout_seconds
    while time.monotonic() < deadline:
        require(bag_process.poll() is None,
                "rosbag player exited before read-only descriptor audit")
        descriptors = open_source_descriptors(bag_process.pid, source_root)
        if any(item["path"].endswith(".db3") for item in descriptors):
            return descriptors
        time.sleep(0.02)
    raise RuntimeError("no live read-only rosbag database descriptor observed")


def run_bag(args, run_directory, environment):
    """Play only the two frozen topics at 1.0x and audit source open flags."""
    bag_path = args.bag_root / "20260708_175258" / "px4_topics"
    bag_log = (run_directory / "bag.log").open("w", encoding="utf-8")
    process = subprocess.Popen([
        "ros2", "bag", "play", str(bag_path), "--rate", "1.0",
        "--topics", "/livox/lidar", "/livox/imu",
        "--delay", "1.0", "--disable-keyboard-controls",
        "--wait-for-all-acked", "10000",
    ], env=environment, stdout=bag_log, stderr=subprocess.STDOUT)
    try:
        descriptors = wait_for_readonly_database(process, args.bag_root)
        write_json(run_directory / "source_open_descriptors.json", descriptors)
        require(process.wait(timeout=130) == 0,
                "rosbag 1.0x playback failed")
    finally:
        stop_process(process)
        bag_log.close()
    time.sleep(3.0)


def load_jsonl(path):
    """Load one finite evidence sequence from JSON Lines."""
    return [json.loads(line) for line in path.read_text(
        encoding="utf-8").splitlines()]


def process_metrics(run_directory):
    """Return CPU seconds and observed RSS/PSS maxima for one target PID."""
    samples = load_jsonl(run_directory / "samples.jsonl")
    require(samples, "process monitor produced no samples")
    summary = json.loads(
        (run_directory / "monitor_summary.json").read_text(encoding="utf-8"))
    environment = summary.get("environment", {})
    exit_status = summary.get("exit", {})
    degradation = summary.get("pss_degradation", {})
    require(summary.get("schema_version") == 1 and
            environment.get("sample_period_ms") == 200,
            "process monitor schema or sample period differs")
    require(exit_status.get("reason") == "target_exited" and
            exit_status.get("error") is None,
            "process monitor did not observe the original target exit")
    require(summary.get("summary_valid") is True and
            summary.get("missed_deadline_samples") == 0 and
            summary.get("samples_dropped_from_summary") == 0,
            "process monitor summary is incomplete")
    require(summary.get("total_samples") == len(samples) and
            degradation.get("readable_samples") == len(samples) and
            degradation.get("unavailable_samples") == 0,
            "process monitor sample or PSS counts differ")
    ticks = max(item["utime_ticks"] + item["stime_ticks"] for item in samples)
    ticks_per_second = os.sysconf("SC_CLK_TCK")
    pss_values = [item["pss_kib"] for item in samples
                  if item["pss_kib"] is not None]
    require(len(pss_values) == len(samples), "PSS was not readable in every sample")
    rss_values = [item["vmrss_kib"] for item in samples]
    return {
        "cpu_seconds": ticks / ticks_per_second,
        "rss_p99_kib": quantile(rss_values, 0.99),
        "rss_maximum_kib": max(rss_values),
        "pss_p99_kib": quantile(pss_values, 0.99),
        "pss_maximum_kib": max(pss_values),
        "sample_count": len(samples),
    }


def quantile(values, probability):
    """Return the linearly interpolated quantile used by D6 measurement tools."""
    ordered = sorted(values)
    position = (len(ordered) - 1) * probability
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def close_values(actual, expected, absolute=1e-9, relative=1e-9):
    """Require equal-length finite arrays within one explicit tolerance."""
    require(len(actual) == len(expected), "compared state arrays differ in length")
    return all(math.isfinite(left) and math.isfinite(right) and
               math.isclose(left, right, abs_tol=absolute, rel_tol=relative)
               for left, right in zip(actual, expected))


def ros_stamp(seconds):
    """Apply the production result-adapter timestamp rounding contract."""
    integral = math.floor(seconds)
    nanoseconds = round((seconds - integral) * 1.0e9)
    if nanoseconds == 1000000000:
        integral += 1
        nanoseconds = 0
    return integral, nanoseconds


def euler_degrees(quaternion):
    """Apply the production x/y/z/w singularity and 57.3-degree formula."""
    require(len(quaternion) == 4 and
            all(math.isfinite(value) for value in quaternion),
            "state quaternion is invalid")
    x, y, z, w = quaternion
    square_x = x * x
    square_y = y * y
    square_z = z * z
    square_w = w * w
    unit = square_x + square_y + square_z + square_w
    require(unit > 0.0, "state quaternion has zero norm")
    test = w * y - z * x
    if test > 0.49999 * unit:
        angles = [2.0 * math.atan2(x, w), math.pi / 2.0, 0.0]
    elif test < -0.49999 * unit:
        angles = [-2.0 * math.atan2(x, w), -math.pi / 2.0, 0.0]
    else:
        angles = [
            math.atan2(2.0 * x * w + 2.0 * y * z,
                       -square_x - square_y + square_z + square_w),
            math.asin(2.0 * test / unit),
            math.atan2(2.0 * z * w + 2.0 * y * x,
                       square_x - square_y - square_z + square_w),
        ]
    return [angle * 57.3 for angle in angles]


def compare_odometry(oracle, odometry):
    """Compare every public position, orientation, and 6x6 covariance value."""
    require(len(oracle) == EXPECTED_RESULTS, "oracle result count differs from 871")
    require(len(odometry) == EXPECTED_RESULTS,
            "installed-node Odometry count differs from 871")
    maximum_error = 0.0
    for index, (reference, observed) in enumerate(zip(oracle, odometry)):
        require(observed["index"] == index and reference["index"] == index,
                "trajectory index is not contiguous")
        expected_stamp = ros_stamp(reference["lidar_end_seconds"])
        require(expected_stamp == (
            observed["stamp_seconds"], observed["stamp_nanoseconds"]),
            f"Odometry timestamp differs at result {index}")
        for key, observed_key in [
                ("position", "position"),
                ("orientation", "orientation"),
                ("odometry_covariance", "covariance")]:
            expected = reference[key]
            actual = observed[observed_key]
            require(close_values(actual, expected),
                    f"Odometry {observed_key} differs at result {index}")
            maximum_error = max(maximum_error,
                                max(abs(a - b) for a, b in zip(actual, expected)))
    return maximum_error


def compare_state_file(oracle, path):
    """Compare node streaming state fields not carried by Odometry."""
    rows = [[float(value) for value in line.split()]
            for line in path.read_text(encoding="utf-8").splitlines()]
    require(len(rows) == EXPECTED_RESULTS,
            "installed-node post-state row count differs from 871")
    maximum_error = 0.0
    for index, (reference, row) in enumerate(zip(oracle, rows)):
        require(len(row) == 26, f"post-state row {index} has the wrong width")
        fields = [
            (0, "relative_begin_seconds", [reference["relative_begin_seconds"]]),
            (1, "body_euler", euler_degrees(reference["orientation"])),
            (4, "position", reference["position"]),
            (7, "extrinsic_euler",
             euler_degrees(reference["extrinsic_orientation"])),
            (10, "extrinsic_translation", reference["extrinsic_translation"]),
            (13, "velocity", reference["velocity"]),
            (16, "gyroscope_bias", reference["gyroscope_bias"]),
            (19, "accelerometer_bias", reference["accelerometer_bias"]),
            (22, "gravity", reference["gravity"]),
        ]
        for offset, name, expected in fields:
            actual = row[offset:offset + len(expected)]
            require(close_values(actual, expected, absolute=2e-5, relative=2e-5),
                    f"streaming state field {name} differs at result {index}")
            maximum_error = max(maximum_error,
                                max(abs(a - b) for a, b in zip(actual, expected)))
        require(math.isfinite(row[25]) and row[25].is_integer() and
                int(row[25]) == reference["undistorted_point_count"],
                f"streaming state point count differs at result {index}")
    return maximum_error


def parse_map_metrics(node_log):
    """Extract physical map and rebuild-log high water from debug records."""
    records = []
    for match in MAP_LOG_PATTERN.finditer(node_log.read_text(
            encoding="utf-8", errors="replace")):
        values = [float(value) for value in match.group(1).split(",")]
        require(len(values) == 6, "map_statistics metrics width differs")
        records.append(values)
    require(len(records) == EXPECTED_RESULTS,
            "installed-node map_statistics count differs from 871")
    for index, record in enumerate(records):
        require(all(math.isfinite(value) and value.is_integer()
                    for value in record),
                f"installed-node map_statistics record {index} is invalid")
        published, live, live_high, live_limit, log_high, log_limit = record
        require(0 <= published <= live <= live_high <= live_limit and
                0 <= log_high <= log_limit,
                f"installed-node map_statistics record {index} exceeded bounds")
    return {
        "published_nodes_high_water": int(max(row[0] for row in records)),
        "live_nodes_high_water": int(max(row[2] for row in records)),
        "live_nodes_limit": int(max(row[3] for row in records)),
        "rebuild_log_operations_high_water": int(max(row[4] for row in records)),
        "rebuild_log_operations_limit": int(max(row[5] for row in records)),
    }


def pcd_metrics(runtime_directory):
    """Count complete finite PCD segment headers without loading point payloads."""
    files = sorted((runtime_directory / "PCD").glob("*.pcd"))
    total_points = 0
    for path in files:
        points = None
        with path.open("rb") as source:
            for raw in source:
                line = raw.decode("ascii", errors="strict").strip()
                if line.startswith("POINTS "):
                    points = int(line.split()[1])
                if line.startswith("DATA "):
                    break
        require(points is not None, f"PCD segment has no POINTS header: {path}")
        total_points += points
    return {"segment_count": len(files), "point_count": total_points}


def validate_oracle(run_directory):
    """Validate public-core input, result, event, fault, and capacity evidence."""
    summary = json.loads((run_directory / "oracle_summary.json").read_text())
    expected_zero = [
        "lidar_adapter_rejected", "imu_adapter_rejected",
        "lidar_core_not_accepted", "imu_core_not_accepted",
        "session_interrupted", "terminal_fault", "evicted_lidar",
        "pool_exhausted_results",
    ]
    require(summary["lidar_messages"] == EXPECTED_LIDAR,
            "oracle did not receive 874 LiDAR messages")
    require(summary["imu_messages"] == EXPECTED_IMU,
            "oracle did not receive 17479 IMU messages")
    require(summary["accepted_lidar"] == EXPECTED_LIDAR and
            summary["accepted_imu"] == EXPECTED_IMU,
            "oracle public input counts differ")
    require(summary["result_count"] == EXPECTED_RESULTS,
            "oracle did not produce 871 results")
    require(summary["session_started"] == 1 and summary["imu_initialized"] == 1,
            "oracle session event counts differ")
    require(all(summary[key] == 0 for key in expected_zero),
            "oracle reported a rejection, eviction, interruption, or fault")
    require(summary["published_nodes_high_water"] <=
            summary["live_nodes_high_water"] <= summary["live_nodes_limit"],
            "oracle physical map ownership exceeded its bound")
    require(summary["rebuild_log_operations_high_water"] <=
            summary["rebuild_log_operations_limit"],
            "oracle rebuild-log high water exceeded its bound")
    evidence = process_metrics(run_directory)
    evidence.update(summary)
    return evidence


def validate_node(run_directory, oracle_results):
    """Validate installed output, trajectory, files, performance, and memory."""
    observer = json.loads((run_directory / "observer_summary.json").read_text())
    require(observer["odometry_count"] == EXPECTED_RESULTS and
            not observer["odometry_capacity_exceeded"],
            "installed Odometry output count/capacity differs")
    for prefix in ["registered_cloud", "body_cloud"]:
        require(observer[f"{prefix}_count"] == EXPECTED_RESULTS,
                f"installed {prefix} count differs from 871")
        require(observer[f"{prefix}_invalid_messages"] == 0 and
                observer[f"{prefix}_nonfinite_points"] == 0,
                f"installed {prefix} payload is invalid")
    odometry = load_jsonl(run_directory / "odometry.jsonl")
    odometry_error = compare_odometry(oracle_results, odometry)
    runtime = run_directory / "runtime"
    state_error = compare_state_file(
        oracle_results, runtime / "Log" / "mat_out.txt")
    timing_rows = (runtime / "Log" / "fast_lio_time_log.csv").read_text(
        encoding="utf-8").splitlines()
    require(len(timing_rows) == EXPECTED_RESULTS + 1,
            "installed timing row count differs from 871")
    latencies_ms = [float(row.split(",")[1]) * 1000.0
                    for row in timing_rows[1:]][100:]
    first_receive_ns = observer["first_odometry_receive_monotonic_ns"]
    last_receive_ns = observer["last_odometry_receive_monotonic_ns"]
    require(first_receive_ns > 0 and last_receive_ns > first_receive_ns,
            "installed Odometry receive clock interval is invalid")
    throughput = ((len(odometry) - 1) * 1.0e9 /
                  (last_receive_ns - first_receive_ns))
    pcd = pcd_metrics(runtime)
    require(pcd["segment_count"] == EXPECTED_PCD_SEGMENTS and
            pcd["point_count"] == EXPECTED_PCD_POINTS,
            "installed PCD segment or point count differs")
    node_log = run_directory / "node.log"
    text = node_log.read_text(encoding="utf-8", errors="replace")
    require("reason=shutdown_complete" in text and
            "reason=core_terminal_fault" not in text and
            "reason=session_interrupted" not in text and
            "reason=caller_result_dropped" not in text and
            "reason=result_pool_exhausted" not in text,
            "installed node reported an unexpected fault/session/drop")
    evidence = process_metrics(run_directory)
    require(evidence["rss_p99_kib"] <= RSS_P99_LIMIT_KIB and
            evidence["rss_maximum_kib"] <= RSS_ABSOLUTE_LIMIT_KIB,
            "installed real-bag RSS exceeded D6-4")
    require(evidence["pss_p99_kib"] <= PSS_P99_LIMIT_KIB and
            evidence["pss_maximum_kib"] <= PSS_ABSOLUTE_LIMIT_KIB,
            "installed real-bag PSS exceeded D6-4")
    evidence.update({
        "output_results": len(odometry),
        "throughput_hz": throughput,
        "latency_p50_ms": quantile(latencies_ms, 0.50),
        "latency_p95_ms": quantile(latencies_ms, 0.95),
        "latency_p99_ms": quantile(latencies_ms, 0.99),
        "latency_maximum_ms": max(latencies_ms),
        "odometry_maximum_error": odometry_error,
        "streaming_state_maximum_error": state_error,
        "runtime_log_bytes": sum(path.stat().st_size for path in
                                 (runtime / "Log").iterdir()),
        "node_log_bytes": node_log.stat().st_size,
        "pcd": pcd,
        "observer": observer,
        "map": parse_map_metrics(node_log),
    })
    require(throughput >= 9.90, "installed result throughput is below 9.90 Hz")
    return evidence


def make_environment(args, run_directory, domain_id):
    """Create process-local ROS/RMW paths without changing host-wide state."""
    environment = os.environ.copy()
    environment["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    environment["ROS_DOMAIN_ID"] = str(domain_id)
    environment["ROS_HOME"] = str(run_directory / "ros_home")
    environment["ROS_LOG_DIR"] = str(run_directory / "ros_log")
    Path(environment["ROS_HOME"]).mkdir()
    Path(environment["ROS_LOG_DIR"]).mkdir()
    return environment


def bracket_source(args, manifest, baseline, run_directory, phase):
    """Validate and save one complete pre/post source snapshot."""
    current = source_snapshot(args.bag_root, manifest)
    require(current == baseline, f"bag source changed at {phase}")
    write_json(run_directory / f"source_{phase}.json", current)


def run_oracle(args, manifest, baseline, repetition):
    """Run one affinity-bound public-core oracle at 1.0x."""
    run_directory = args.output_root / f"oracle_rep{repetition}"
    run_directory.mkdir()
    bracket_source(args, manifest, baseline, run_directory, "before")
    environment = make_environment(
        args, run_directory, args.domain_base + 2 * repetition)
    ready = run_directory / "oracle.ready"
    log = (run_directory / "oracle.log").open("w", encoding="utf-8")
    target = subprocess.Popen([
        "taskset", "-c", args.cpu_affinity, str(args.oracle),
        "--output-directory", str(run_directory),
        "--ready-file", str(ready), "--ros-args",
        "--params-file", str(args.config),
    ], env=environment, stdout=log, stderr=subprocess.STDOUT)
    monitor = monitor_log = None
    try:
        wait_for_path(target, ready, 20, "public-core oracle")
        monitor, monitor_log = start_monitor(
            args, target, run_directory, environment)
        run_bag(args, run_directory, environment)
        require(stop_process(target) == 0, "public-core oracle did not stop normally")
        require(monitor.wait(timeout=20) == 0, "oracle memory monitor failed")
    finally:
        stop_process(target)
        stop_process(monitor)
        log.close()
        if monitor_log is not None:
            monitor_log.close()
    bracket_source(args, manifest, baseline, run_directory, "after")
    evidence = validate_oracle(run_directory)
    write_json(run_directory / "result.json", evidence)
    return run_directory, evidence


def run_node(args, manifest, baseline, repetition, oracle_results):
    """Run one affinity-bound installed production node at 1.0x."""
    run_directory = args.output_root / f"node_rep{repetition}"
    run_directory.mkdir()
    (run_directory / "runtime").mkdir()
    bracket_source(args, manifest, baseline, run_directory, "before")
    environment = make_environment(
        args, run_directory, args.domain_base + 2 * repetition + 1)
    node_log = (run_directory / "node.log").open("w", encoding="utf-8")
    target = subprocess.Popen([
        "taskset", "-c", args.cpu_affinity, str(args.node), "--ros-args",
        "--params-file", str(args.config),
        "-p", f"common/output_directory:={run_directory / 'runtime'}",
        "-p", "runtime_pos_log_enable:=true",
        "-p", "pcd_save/pcd_save_en:=true",
        "--log-level", "laserMapping:=debug",
    ], env=environment, stdout=node_log, stderr=subprocess.STDOUT)
    observer = monitor = None
    observer_log = monitor_log = None
    try:
        wait_for_log(target, run_directory / "node.log",
                     "reason=startup_complete", 20)
        observer_ready = run_directory / "observer.ready"
        observer_log = (run_directory / "observer.log").open(
            "w", encoding="utf-8")
        observer = subprocess.Popen([
            str(args.observer), "--output-directory", str(run_directory),
            "--ready-file", str(observer_ready),
        ], env=environment, stdout=observer_log, stderr=subprocess.STDOUT)
        wait_for_path(observer, observer_ready, 20, "output observer")
        monitor, monitor_log = start_monitor(
            args, target, run_directory, environment)
        run_bag(args, run_directory, environment)
        require(stop_process(target) == 0, "installed node did not stop normally")
        require(monitor.wait(timeout=20) == 0, "node memory monitor failed")
        require(stop_process(observer) == 0, "output observer did not stop normally")
    finally:
        stop_process(target)
        stop_process(observer)
        stop_process(monitor)
        node_log.close()
        if observer_log is not None:
            observer_log.close()
        if monitor_log is not None:
            monitor_log.close()
    bracket_source(args, manifest, baseline, run_directory, "after")
    evidence = validate_node(run_directory, oracle_results)
    write_json(run_directory / "result.json", evidence)
    return run_directory, evidence


def compare_oracle_repetitions(reference, candidate, repetition):
    """Require deterministic state/covariance across repeated oracle runs."""
    require(len(reference) == len(candidate),
            f"oracle repetition {repetition} result count differs")
    keys = [
        "position", "rotation", "orientation", "extrinsic_rotation",
        "extrinsic_orientation", "extrinsic_translation", "velocity",
        "gyroscope_bias", "accelerometer_bias", "gravity",
        "odometry_covariance", "state_covariance",
    ]
    for index, (left, right) in enumerate(zip(reference, candidate)):
        require(left["lidar_begin_seconds"] == right["lidar_begin_seconds"] and
                left["lidar_end_seconds"] == right["lidar_end_seconds"],
                f"oracle repetition {repetition} timestamps differ at {index}")
        for key in keys:
            require(close_values(left[key], right[key]),
                    f"oracle repetition {repetition} {key} differs at {index}")


def aggregate_results(oracle_runs, node_runs):
    """Apply frozen three-run median and worst-run performance thresholds."""
    p95 = [run["latency_p95_ms"] for run in node_runs]
    p99 = [run["latency_p99_ms"] for run in node_runs]
    cpu = [run["cpu_seconds"] for run in node_runs]
    aggregate = {
        "schema_version": 1,
        "rmw": "rmw_cyclonedds_cpp",
        "repetitions": len(node_runs),
        "oracle_runs": oracle_runs,
        "node_runs": node_runs,
        "latency_p95_median_ms": statistics.median(p95),
        "latency_p95_worst_ms": max(p95),
        "latency_p99_median_ms": statistics.median(p99),
        "latency_p99_worst_ms": max(p99),
        "cpu_median_seconds": statistics.median(cpu),
        "cpu_worst_seconds": max(cpu),
    }
    require(aggregate["latency_p95_median_ms"] <= 5.00,
            "P95 median exceeds 5.00 ms")
    require(aggregate["latency_p95_worst_ms"] <= 5.25,
            "P95 worst run exceeds 5.25 ms")
    require(aggregate["latency_p99_median_ms"] <= 5.30,
            "P99 median exceeds 5.30 ms")
    require(aggregate["latency_p99_worst_ms"] <= 5.60,
            "P99 worst run exceeds 5.60 ms")
    require(aggregate["cpu_median_seconds"] <= 41.2,
            "CPU median exceeds 41.2 seconds")
    require(aggregate["cpu_worst_seconds"] <= 42.0,
            "CPU worst run exceeds 42.0 seconds")
    return aggregate


def run_acceptance(args):
    """Run three paired repetitions with an immutable source between each."""
    required = [args.node, args.config, args.oracle, args.observer,
                args.monitor, args.manifest]
    for path in required:
        require(path.is_file(), f"required acceptance path is missing: {path}")
    require(args.repetitions == 3, "D6-13 requires exactly three repetitions")
    require(not args.output_root.exists(), "output root must be a new path")
    args.output_root.mkdir(parents=True)
    manifest = load_manifest(args.manifest)
    baseline = source_snapshot(args.bag_root, manifest)
    write_json(args.output_root / "source_baseline.json", baseline)
    oracle_evidence = []
    node_evidence = []
    reference_oracle = None
    for repetition in range(1, args.repetitions + 1):
        oracle_directory, oracle_result = run_oracle(
            args, manifest, baseline, repetition)
        oracle_results = load_jsonl(oracle_directory / "oracle_results.jsonl")
        if reference_oracle is None:
            reference_oracle = oracle_results
        else:
            compare_oracle_repetitions(
                reference_oracle, oracle_results, repetition)
        _, node_result = run_node(
            args, manifest, baseline, repetition, oracle_results)
        oracle_evidence.append(oracle_result)
        node_evidence.append(node_result)
    final_snapshot = source_snapshot(args.bag_root, manifest)
    require(final_snapshot == baseline, "bag source changed after all repetitions")
    aggregate = aggregate_results(oracle_evidence, node_evidence)
    write_json(args.output_root / "result.json", aggregate)


def main():
    """Report one concise failure while preserving completed run evidence."""
    try:
        run_acceptance(parse_arguments())
    except (OSError, RuntimeError, subprocess.SubprocessError,
            json.JSONDecodeError, ValueError) as error:
        print(f"phase6_mid360_replay_test: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
