#!/usr/bin/env python3
"""Stream externally observed memory for one identity-checked process.

Interface: ``monitor_process_memory.py --pid PID --samples-jsonl FILE
--summary-json FILE`` samples only that PID. Optional driver markers use
``CLOCK_MONOTONIC_NS<TAB>phase`` lines in a pre-created FIFO. Outputs are JSON.

Boundary: this test tool never discovers ROS processes, enters the target,
changes allocator/system settings, or interprets driver markers as internal
node progress. Its summary storage is fixed at 4096 samples.
"""

import argparse
import json
import os
import platform
import sys
import time
from pathlib import Path

from phase6_memory_monitor_lib import (
    MAX_SUMMARY_SAMPLES,
    PhaseReader,
    ProcessIdentityError,
    bounded_sample_buffer,
    parse_proc_stat,
    read_process_sample,
    summarize_pss_degradation,
    summarize_samples,
)


def parse_arguments():
    """Parse the explicit target, output, sampling, and bounded-window options."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--pid", type=int, required=True)
    parser.add_argument("--samples-jsonl", type=Path, required=True)
    parser.add_argument("--summary-json", type=Path, required=True)
    parser.add_argument("--phase-fifo", type=Path)
    parser.add_argument("--proc-root", type=Path, default=Path("/proc"))
    parser.add_argument("--expected-starttime", type=int)
    parser.add_argument("--sample-period-ms", type=int, default=200)
    parser.add_argument("--warmup-samples", type=int, default=300)
    parser.add_argument("--window-seconds", type=float, default=30.0)
    parser.add_argument("--step-seconds", type=float, default=5.0)
    parser.add_argument("--max-samples", type=int, default=0)
    return parser.parse_args()


def validate_arguments(args):
    """Reject invalid bounds before opening output or proc files."""
    if args.pid <= 0 or args.sample_period_ms <= 0 or args.warmup_samples < 0:
        raise ValueError("pid, sample period, or warmup is invalid")
    if args.window_seconds <= 0.0 or args.step_seconds <= 0.0:
        raise ValueError("window and step must be positive")
    if args.max_samples < 0 or args.max_samples > MAX_SUMMARY_SAMPLES:
        raise ValueError("max-samples must be in [0, 4096]")


def initial_starttime(proc_root, pid):
    """Read the target starttime before the first output file is opened."""
    text = (proc_root / str(pid) / "stat").read_text(encoding="utf-8")
    return parse_proc_stat(text)["starttime"]


def attach_phase(sample, marker):
    """Copy the latest external driver marker into one output sample."""
    defaults = {
        "driver_phase": None,
        "phase_send_monotonic_ns": None,
        "phase_receive_monotonic_ns": None,
    }
    sample.update(marker if marker is not None else defaults)


def write_summary(args, expected_starttime, samples, total_samples,
                  missing_samples, observed_phases, exit_reason, error):
    """Atomically replace the bounded JSON summary after sampling stops."""
    period_seconds = args.sample_period_ms / 1000.0
    summary = {
        "schema_version": 1,
        "target": {"pid": args.pid, "starttime": expected_starttime},
        "environment": {
            "uname": list(platform.uname()),
            "clock_ticks_per_second": os.sysconf("SC_CLK_TCK"),
            "page_size": os.sysconf("SC_PAGE_SIZE"),
            "sample_period_ms": args.sample_period_ms,
        },
        "exit": {"reason": exit_reason, "error": error},
        "total_samples": total_samples,
        "samples_dropped_from_summary": total_samples - len(samples),
        "missed_deadline_samples": missing_samples,
        "driver_phases_observed": observed_phases,
        "summary_valid": total_samples <= MAX_SUMMARY_SAMPLES and error is None,
        "metrics": summarize_samples(
            samples, args.warmup_samples, period_seconds,
            args.window_seconds, args.step_seconds),
        "pss_degradation": summarize_pss_degradation(samples),
        "driver_phase_is_external_input_boundary": True,
    }
    temporary = args.summary_json.with_suffix(args.summary_json.suffix + ".tmp")
    temporary.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n",
                         encoding="utf-8")
    temporary.replace(args.summary_json)


def sample_process(args, expected_starttime):
    """Run the bounded sampling loop and return its explicit exit disposition."""
    period_seconds = args.sample_period_ms / 1000.0
    samples = bounded_sample_buffer()
    total_samples = 0
    missing_samples = 0
    exit_reason = "max_samples"
    error = None
    phase_reader = PhaseReader(args.phase_fifo) if args.phase_fifo else None
    observed_phases = []
    next_deadline = time.monotonic()
    try:
        with args.samples_jsonl.open("w", encoding="utf-8") as output:
            while args.max_samples == 0 or total_samples < args.max_samples:
                marker = phase_reader.poll() if phase_reader else None
                if phase_reader:
                    observed_phases = list(phase_reader.observed_phases)
                try:
                    sample = read_process_sample(
                        args.proc_root, args.pid, expected_starttime)
                except FileNotFoundError:
                    exit_reason = "target_exited"
                    break
                sample["monotonic_ns"] = time.monotonic_ns()
                attach_phase(sample, marker)
                output.write(json.dumps(sample, sort_keys=True) + "\n")
                output.flush()
                samples.append(sample)
                total_samples += 1
                next_deadline += period_seconds
                delay = next_deadline - time.monotonic()
                if delay < -period_seconds:
                    skipped = int(-delay / period_seconds)
                    missing_samples += skipped
                    next_deadline += skipped * period_seconds
                time.sleep(max(0.0, min(period_seconds, next_deadline - time.monotonic())))
    except ProcessIdentityError as identity_error:
        exit_reason = "identity_changed"
        error = str(identity_error)
    except (OSError, ValueError) as sampling_error:
        exit_reason = "sampling_error"
        error = f"{type(sampling_error).__name__}: {sampling_error}"
    finally:
        if phase_reader:
            phase_reader.close()
    write_summary(args, expected_starttime, samples, total_samples,
                  missing_samples, observed_phases, exit_reason, error)
    return 0 if error is None else 3


def main():
    """Validate inputs, bind the initial identity, and run the monitor."""
    args = parse_arguments()
    try:
        validate_arguments(args)
        observed = initial_starttime(args.proc_root, args.pid)
        expected = args.expected_starttime if args.expected_starttime is not None else observed
        if observed != expected:
            raise ProcessIdentityError(
                f"pid {args.pid} initial starttime {observed} != {expected}")
        return sample_process(args, expected)
    except (OSError, ValueError, ProcessIdentityError) as error:
        print(f"monitor_process_memory: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
