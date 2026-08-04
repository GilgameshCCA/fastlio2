#!/usr/bin/env python3
"""Run installed ROS 2 processes through the phase-six memory envelope.

Each repetition measures one no-input node and one public-ROS-driven node.
The PID+starttime monitor attaches before each input phase. Driver/monitor
processes are outside measured RSS/PSS. The script owns only its child
processes and exact output directory and never calls internals.
"""

import argparse
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path


RSS_P99_LIMIT_KIB = 131072
PSS_P99_LIMIT_KIB = 122880
RSS_ABSOLUTE_LIMIT_KIB = 147456
PSS_ABSOLUTE_LIMIT_KIB = 139264
SLOPE_UPPER_LIMIT_KIB_PER_MIN = 64.0
FIRST_LAST_LIMIT_KIB = 4096.0
MAP_LOG_PATTERN = re.compile(
    r"reason=map_statistics .*values=\[([^]]+)\] metrics=\[([^]]+)\]")


def parse_arguments():
    """Parse exact installed-node, driver, monitor, and output paths."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--node", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--driver", type=Path, required=True)
    parser.add_argument("--fault-process", type=Path, required=True)
    parser.add_argument("--monitor", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--rmw", required=True)
    parser.add_argument("--setup-seconds", type=float, default=5.0)
    parser.add_argument("--warmup-seconds", type=float, default=60.0)
    parser.add_argument("--evaluation-seconds", type=float, default=600.0)
    parser.add_argument("--repetitions", type=int, default=3)
    parser.add_argument("--smoke", action="store_true")
    return parser.parse_args()


def require(condition, message):
    """Raise one stable orchestration failure when a contract differs."""
    if not condition:
        raise RuntimeError(message)


def wait_for_log(process, log_path, marker, timeout_seconds):
    """Wait for one flushed node log marker while detecting early exit."""
    deadline = time.monotonic() + timeout_seconds
    while time.monotonic() < deadline:
        require(process.poll() is None, "installed node exited before startup")
        if log_path.exists() and marker in log_path.read_text(
                encoding="utf-8", errors="replace"):
            return
        time.sleep(0.05)
    raise RuntimeError(f"installed node log did not contain {marker}")


def stop_process(process, interrupt=True, timeout_seconds=15):
    """Interrupt and reap one owned process, escalating only after timeout."""
    if process is None or process.poll() is not None:
        return process.returncode if process is not None else None
    process.send_signal(signal.SIGINT if interrupt else signal.SIGTERM)
    try:
        return process.wait(timeout=timeout_seconds)
    except subprocess.TimeoutExpired:
        process.kill()
        return process.wait(timeout=5)


def make_environment(args, output_root, repetition):
    """Create one isolated ROS environment for a measured child process."""
    environment = os.environ.copy()
    environment["RMW_IMPLEMENTATION"] = args.rmw
    domain_base = int(environment.get("ROS_DOMAIN_ID", "150"))
    environment["ROS_DOMAIN_ID"] = str(domain_base + repetition - 1)
    environment["ROS_HOME"] = str(output_root / "ros_home")
    environment["ROS_LOG_DIR"] = str(output_root / "ros_log")
    Path(environment["ROS_HOME"]).mkdir()
    Path(environment["ROS_LOG_DIR"]).mkdir()
    return environment


def write_phase(output, phase):
    """Write and flush one monotonic external-input phase marker."""
    output.write(f"{time.monotonic_ns()}\t{phase}\n")
    output.flush()


def load_evaluation_samples(samples_path):
    """Load only externally marked evaluate samples from bounded JSONL."""
    samples = []
    for line in samples_path.read_text(encoding="utf-8").splitlines():
        sample = json.loads(line)
        phase = sample.get("driver_phase")
        if phase == "evaluate":
            samples.append(sample)
    return samples


def require_metric(metric, p99_limit, absolute_limit, name):
    """Apply the frozen D6-4 P99, absolute, trend, and first/last limits."""
    require(metric is not None, f"{name} metric is unavailable")
    require(metric["nonoverlap_window_count"] >= 20,
            f"{name} has fewer than 20 trend windows")
    require(metric["rolling_p99_maximum"] <= p99_limit,
            f"{name} rolling P99 exceeded D6-4")
    require(metric["maximum"] <= absolute_limit,
            f"{name} absolute maximum exceeded D6-4")
    require(metric["slope_upper_95_kib_per_min"] <=
            SLOPE_UPPER_LIMIT_KIB_PER_MIN,
            f"{name} slope upper bound exceeded D6-4")
    require(metric["first_last_three_window_p99_delta_kib"] <=
            FIRST_LAST_LIMIT_KIB,
            f"{name} first/last delta exceeded D6-4")


def validate_run(args, monitor_summary, driver_summary, samples_path, node_log):
    """Validate process identity, memory, public outputs, sessions, and stop."""
    sys.path.insert(0, str(args.monitor.parent))
    from phase6_memory_monitor_lib import summarize_samples

    samples = load_evaluation_samples(samples_path)
    require(len(samples) >= 3000 or args.smoke,
            "installed process has fewer than 3000 evaluation samples")
    require(monitor_summary["exit"]["reason"] == "target_exited",
            "monitor did not observe the original target exit")
    require(monitor_summary["summary_valid"], "monitor summary is invalid")
    require(monitor_summary["missed_deadline_samples"] == 0,
            "monitor missed one or more sample deadlines")
    require(monitor_summary["pss_degradation"]["unavailable_samples"] == 0,
            "installed process PSS was not fully readable")
    phases = set(monitor_summary["driver_phases_observed"])
    require({"setup", "warmup", "evaluate", "fault", "stop"} <= phases,
            "driver phase sequence is incomplete")

    if not args.smoke:
        metrics = summarize_samples(samples, 0, 0.2, 30.0, 5.0)
        require_metric(metrics["vmrss_kib"], RSS_P99_LIMIT_KIB,
                       RSS_ABSOLUTE_LIMIT_KIB, "RSS")
        require_metric(metrics["pss_kib"], PSS_P99_LIMIT_KIB,
                       PSS_ABSOLUTE_LIMIT_KIB, "PSS")

    require(driver_summary["lidar_published"] >= 10,
            "synthetic LiDAR stream was incomplete")
    require(driver_summary["imu_published"] ==
            10 * driver_summary["lidar_published"],
            "synthetic LiDAR/IMU rates differ from 10/100 Hz")
    expected_rollbacks = 2 if args.smoke else 130
    require(driver_summary["rollbacks"] == expected_rollbacks,
            "warmup/evaluation session replacement count differs")
    require(driver_summary["invalid_lidar_published"] == 1,
            "fault segment did not publish exactly one invalid LiDAR")
    require(driver_summary["odometry_received"] >= 1,
            "installed node produced no odometry")
    require(driver_summary["cloud_received"] >= 1,
            "installed node produced no registered cloud")
    require(driver_summary["path_received"] >= 1,
            "installed node produced no bounded Path")
    require(driver_summary["maximum_path_poses"] <= 1000,
            "installed Path exceeded its frozen bound")

    text = node_log.read_text(encoding="utf-8", errors="replace")
    for marker in [
            "reason=startup_complete", "reason=input_adapter_rejected",
            "reason=session_summary", "reason=shutdown_complete"]:
        require(marker in text, f"installed node log lacks {marker}")
    require(text.count("reason=session_interrupted") == expected_rollbacks,
            "installed node cold session switch count differs")
    require("reason=core_terminal_fault" not in text,
            "installed normal run reported a core terminal fault")
    pcd_files = sorted((args.output_root / "runtime" / "PCD").glob("*.pcd"))
    require(pcd_files and all(path.stat().st_size > 0 for path in pcd_files),
            "installed PCD segmentation produced no complete file")
    require("reason=pcd_segment_saved" in text,
            "installed node log lacks a committed PCD segment")
    timing = args.output_root / "runtime" / "Log" / "fast_lio_time_log.csv"
    require(timing.is_file() and len(timing.read_text(
        encoding="utf-8").splitlines()) > 1,
        "installed timing stream contains no result row")

    map_metrics = []
    for match in MAP_LOG_PATTERN.finditer(text):
        logical = [int(value) for value in match.group(1).split(",")]
        physical = [float(value) for value in match.group(2).split(",")]
        require(len(logical) == 6 and len(physical) == 6,
                "installed map log width differs")
        map_metrics.append({"logical": logical, "metrics": physical})
    require(map_metrics, "installed node emitted no physical map metrics")
    for record in map_metrics:
        published, live, live_high, live_limit, log_high, log_limit = \
            record["metrics"]
        require(0 <= published <= live <= live_limit and
                live <= live_high <= live_limit and
                0 <= log_high <= log_limit,
                "installed map or rebuild-log metric exceeded its bound")
    require(args.smoke or
            max(row["metrics"][0] for row in map_metrics) >
            min(row["metrics"][0] for row in map_metrics),
            "installed synthetic run did not grow the physical map")
    require(args.smoke or
            max(row["logical"][5] for row in map_metrics) > 0,
            "installed synthetic run did not move and delete the local map")
    return metrics if not args.smoke else None


def validate_no_input_run(
        args, monitor_summary, samples_path, node_log):
    """Validate the exact installed-node no-input process envelope."""
    sys.path.insert(0, str(args.monitor.parent))
    from phase6_memory_monitor_lib import summarize_samples

    samples = load_evaluation_samples(samples_path)
    require(len(samples) >= 3000 or args.smoke,
            "no-input process has fewer than 3000 evaluation samples")
    require(monitor_summary["exit"]["reason"] == "target_exited",
            "no-input monitor did not observe the original target exit")
    require(monitor_summary["summary_valid"],
            "no-input monitor summary is invalid")
    require(monitor_summary["missed_deadline_samples"] == 0,
            "no-input monitor missed one or more sample deadlines")
    require(monitor_summary["pss_degradation"]["unavailable_samples"] == 0,
            "no-input process PSS was not fully readable")
    phases = set(monitor_summary["driver_phases_observed"])
    require({"setup", "warmup", "evaluate", "stop"} <= phases,
            "no-input phase sequence is incomplete")

    metrics = None
    if not args.smoke:
        metrics = summarize_samples(samples, 0, 0.2, 30.0, 5.0)
        require_metric(metrics["vmrss_kib"], RSS_P99_LIMIT_KIB,
                       RSS_ABSOLUTE_LIMIT_KIB, "no-input RSS")
        require_metric(metrics["pss_kib"], PSS_P99_LIMIT_KIB,
                       PSS_ABSOLUTE_LIMIT_KIB, "no-input PSS")
    text = node_log.read_text(encoding="utf-8", errors="replace")
    require("reason=startup_complete" in text and
            "reason=shutdown_complete" in text,
            "no-input node lifecycle markers are incomplete")
    require("reason=core_terminal_fault" not in text,
            "no-input node reported a core terminal fault")
    return metrics


def run_fault_stop(args, environment, output):
    """Run the production map-capacity fault-stop under the selected RMW."""
    with output.open("w", encoding="utf-8") as log:
        result = subprocess.run(
            [str(args.fault_process)], env=environment, stdout=log,
            stderr=subprocess.STDOUT, timeout=180, check=False)
    require(result.returncode == 1,
            "production fault-stop process did not return its frozen failure")
    text = output.read_text(encoding="utf-8", errors="replace")
    marker = "reason=core_terminal_fault"
    require(marker in text and "values=[8," in text[text.index(marker):],
            "production fault-stop log lacks the kMapCapacity reason")
    require("reason=map_statistics" not in text[text.index(marker):],
            "production fault-stop emitted a result after kMapCapacity")


def run_no_input_once(args, repetition):
    """Measure one installed node for the manifest's exact no-input window."""
    for path in [args.node, args.config, args.monitor]:
        require(path.is_file(), f"required phase-six path is missing: {path}")
    if args.output_root.exists():
        shutil.rmtree(args.output_root)
    args.output_root.mkdir(parents=True)
    runtime_root = args.output_root / "runtime"
    runtime_root.mkdir()
    phase_fifo = args.output_root / "driver_phase.fifo"
    os.mkfifo(phase_fifo)
    node_log = args.output_root / "node.log"
    samples_path = args.output_root / "samples.jsonl"
    monitor_summary_path = args.output_root / "monitor_summary.json"
    environment = make_environment(args, args.output_root, repetition)

    node = monitor = None
    node_output = None
    try:
        node_output = node_log.open("w", encoding="utf-8")
        node = subprocess.Popen([
            str(args.node), "--ros-args", "--params-file", str(args.config),
            "-p", f"common/output_directory:={runtime_root}",
            "--log-level", "laserMapping:=debug",
        ], env=environment, stdout=node_output, stderr=subprocess.STDOUT)
        wait_for_log(node, node_log, "reason=startup_complete", 15)
        monitor = subprocess.Popen([
            sys.executable, str(args.monitor), "--pid", str(node.pid),
            "--samples-jsonl", str(samples_path),
            "--summary-json", str(monitor_summary_path),
            "--phase-fifo", str(phase_fifo), "--sample-period-ms", "200",
            "--warmup-samples", "0", "--window-seconds", "30",
            "--step-seconds", "5", "--max-samples", "4096",
        ], env=environment, stdout=subprocess.DEVNULL,
            stderr=(args.output_root / "monitor.log").open(
                "w", encoding="utf-8"))
        time.sleep(0.3)
        require(monitor.poll() is None,
                "no-input memory monitor exited before phase input")
        with phase_fifo.open("w", encoding="utf-8") as phases:
            write_phase(phases, "setup")
            time.sleep(args.setup_seconds)
            write_phase(phases, "warmup")
            time.sleep(args.warmup_seconds)
            write_phase(phases, "evaluate")
            time.sleep(args.evaluation_seconds)
            write_phase(phases, "stop")
            time.sleep(0.3)

        require(stop_process(node) == 0,
                "no-input installed node did not stop normally")
        node_output.close()
        node_output = None
        require(monitor.wait(timeout=20) == 0,
                "no-input memory monitor failed")
        monitor_summary = json.loads(monitor_summary_path.read_text())
        metrics = validate_no_input_run(
            args, monitor_summary, samples_path, node_log)
        result = {
            "schema_version": 1,
            "case": "ros2_no_input",
            "repetition": repetition,
            "ros_domain_id": int(environment["ROS_DOMAIN_ID"]),
            "rmw": args.rmw,
            "monitor": monitor_summary,
            "evaluation_metrics": metrics,
            "normal_exit_code": node.returncode,
        }
        (args.output_root / "result.json").write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n")
        return result
    finally:
        stop_process(node)
        stop_process(monitor, interrupt=False)
        if node_output is not None:
            node_output.close()


def run_envelope_once(args, repetition):
    """Start, monitor, drive, stop, and validate one independent run."""
    for path in [args.node, args.config, args.driver,
                 args.fault_process, args.monitor]:
        require(path.is_file(), f"required phase-six path is missing: {path}")
    if args.output_root.exists():
        shutil.rmtree(args.output_root)
    args.output_root.mkdir(parents=True)
    runtime_root = args.output_root / "runtime"
    runtime_root.mkdir()
    phase_fifo = args.output_root / "driver_phase.fifo"
    os.mkfifo(phase_fifo)
    node_log = args.output_root / "node.log"
    driver_log = args.output_root / "driver.log"
    driver_summary_path = args.output_root / "driver_summary.json"
    samples_path = args.output_root / "samples.jsonl"
    monitor_summary_path = args.output_root / "monitor_summary.json"

    environment = make_environment(args, args.output_root, repetition)

    node = monitor = driver = None
    try:
        node_output = node_log.open("w", encoding="utf-8")
        node = subprocess.Popen([
            str(args.node), "--ros-args", "--params-file", str(args.config),
            "-p", f"common/output_directory:={runtime_root}",
            "-p", "publish/path_en:=true",
            "-p", "point_filter_num:=1",
            "-p", "preprocess/blind:=0.01",
            "-p", "runtime_pos_log_enable:=true",
            "-p", "pcd_save/pcd_save_en:=true",
            "--log-level", "laserMapping:=debug",
        ], env=environment, stdout=node_output, stderr=subprocess.STDOUT)
        wait_for_log(node, node_log, "reason=startup_complete", 15)

        monitor = subprocess.Popen([
            sys.executable, str(args.monitor), "--pid", str(node.pid),
            "--samples-jsonl", str(samples_path),
            "--summary-json", str(monitor_summary_path),
            "--phase-fifo", str(phase_fifo), "--sample-period-ms", "200",
            "--warmup-samples", "0", "--window-seconds", "30",
            "--step-seconds", "5", "--max-samples", "4096",
        ], env=environment, stdout=subprocess.DEVNULL,
            stderr=(args.output_root / "monitor.log").open("w", encoding="utf-8"))
        time.sleep(0.3)
        require(monitor.poll() is None, "memory monitor exited before driver input")

        driver_output = driver_log.open("w", encoding="utf-8")
        driver = subprocess.Popen([
            str(args.driver), "--phase-fifo", str(phase_fifo),
            "--summary-json", str(driver_summary_path),
            "--setup-seconds", str(args.setup_seconds),
            "--warmup-seconds", str(args.warmup_seconds),
            "--evaluation-seconds", str(args.evaluation_seconds),
            "--warmup-rollbacks", "1" if args.smoke else "10",
            "--evaluation-rollbacks", "1" if args.smoke else "120",
        ], env=environment, stdout=driver_output, stderr=subprocess.STDOUT)
        timeout = (args.setup_seconds + args.warmup_seconds +
                   args.evaluation_seconds + 45.0)
        require(driver.wait(timeout=timeout) == 0,
                "phase-six ROS 2 driver failed")
        require(stop_process(node) == 0, "installed node did not stop normally")
        node_output.close()
        driver_output.close()
        require(monitor.wait(timeout=20) == 0, "memory monitor failed")

        monitor_summary = json.loads(monitor_summary_path.read_text())
        driver_summary = json.loads(driver_summary_path.read_text())
        metrics = validate_run(
            args, monitor_summary, driver_summary, samples_path, node_log)
        run_fault_stop(
            args, environment, args.output_root / "fault_stop.log")
        result = {
            "schema_version": 1,
            "repetition": repetition,
            "ros_domain_id": int(environment["ROS_DOMAIN_ID"]),
            "rmw": args.rmw,
            "driver": driver_summary,
            "monitor": monitor_summary,
            "evaluation_metrics": metrics,
            "normal_exit_code": node.returncode,
            "fault_exit_code": 1,
        }
        (args.output_root / "result.json").write_text(
            json.dumps(result, indent=2, sort_keys=True) + "\n")
        return result
    finally:
        stop_process(driver, interrupt=False)
        stop_process(node)
        stop_process(monitor, interrupt=False)


def run_envelope(args):
    """Run and preserve three independently judged repetitions for one RMW."""
    required_repetitions = 1 if args.smoke else 3
    require(args.repetitions == required_repetitions,
            "phase-six process envelope repetition count differs")
    aggregate_root = args.output_root
    if aggregate_root.exists():
        shutil.rmtree(aggregate_root)
    aggregate_root.mkdir(parents=True)
    no_input_runs = []
    for repetition in range(1, args.repetitions + 1):
        repetition_args = argparse.Namespace(**vars(args))
        repetition_args.output_root = (
            aggregate_root / f"no_input_rep{repetition}")
        no_input_runs.append(run_no_input_once(repetition_args, repetition))
    runs = []
    for repetition in range(1, args.repetitions + 1):
        repetition_args = argparse.Namespace(**vars(args))
        repetition_args.output_root = aggregate_root / f"rep{repetition}"
        runs.append(run_envelope_once(repetition_args, repetition))
    aggregate = {
        "schema_version": 1,
        "rmw": args.rmw,
        "repetitions": args.repetitions,
        "no_input_runs": no_input_runs,
        "runs": runs,
    }
    (aggregate_root / "result.json").write_text(
        json.dumps(aggregate, indent=2, sort_keys=True) + "\n")


def main():
    """Report one concise failure or leave complete machine-readable evidence."""
    try:
        run_envelope(parse_arguments())
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        print(f"phase6_memory_envelope_test: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
