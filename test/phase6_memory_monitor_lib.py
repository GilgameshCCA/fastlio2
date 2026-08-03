"""Bounded helpers for the phase-six external process-memory monitor.

The public helpers read one explicitly selected ``/proc/<pid>`` identity,
consume test-driver FIFO markers, and summarize at most 4096 samples. The
module owns no process, ROS entity, allocator hook, or output file. Callers
must not treat driver markers as evidence of node-internal progress.
"""

import errno
import math
import os
import statistics
import time
from collections import deque
from pathlib import Path


MAX_SUMMARY_SAMPLES = 4096
MAX_PHASE_BUFFER_BYTES = 4096
PHASE_ORDER = ("setup", "warmup", "evaluate", "fault", "stop")
VALID_PHASES = frozenset(PHASE_ORDER)


class ProcessIdentityError(RuntimeError):
    """Report a PID start-time change without sampling the replacement."""


def bounded_sample_buffer():
    """Create the fixed-capacity sample buffer used for final summaries."""
    return deque(maxlen=MAX_SUMMARY_SAMPLES)


def parse_proc_stat(text):
    """Return state, CPU ticks, and starttime from one Linux proc stat record."""
    closing = text.rfind(")")
    if closing < 0:
        raise ValueError("proc stat has no closing command delimiter")
    fields = text[closing + 2:].split()
    if len(fields) <= 19:
        raise ValueError("proc stat is shorter than field 22")
    return {
        "state": fields[0],
        "utime_ticks": int(fields[11]),
        "stime_ticks": int(fields[12]),
        "starttime": int(fields[19]),
    }


def read_status(path):
    """Read required RSS, anonymous RSS, and thread fields from proc status."""
    values = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        key, separator, rest = line.partition(":")
        if separator and key in {"VmRSS", "RssAnon", "Threads"}:
            values[key] = int(rest.strip().split()[0])
    missing = {"VmRSS", "RssAnon", "Threads"} - set(values)
    if missing:
        raise ValueError(f"proc status missing {sorted(missing)}")
    return values


def read_smaps_rollup(path):
    """Read PSS and anonymous totals or return an errno-qualified degradation."""
    try:
        text = path.read_text(encoding="utf-8")
    except OSError as error:
        return None, None, error.errno or errno.EIO, str(error)
    values = {}
    for line in text.splitlines():
        key, separator, rest = line.partition(":")
        if separator and key in {"Pss", "Anonymous"}:
            values[key] = int(rest.strip().split()[0])
    if {"Pss", "Anonymous"} - set(values):
        return None, None, errno.ENODATA, "smaps_rollup missing Pss or Anonymous"
    return values["Pss"], values["Anonymous"], None, None


def read_process_identity(process_dir, pid, expected_starttime):
    """Read and validate one live PID identity from its proc stat record."""
    stat = parse_proc_stat(
        (process_dir / "stat").read_text(encoding="utf-8"))
    if stat["starttime"] != expected_starttime:
        raise ProcessIdentityError(
            f"pid {pid} starttime changed from {expected_starttime} "
            f"to {stat['starttime']}")
    if stat["state"] in {"Z", "X"}:
        raise FileNotFoundError(
            f"pid {pid} has exited with state {stat['state']}")
    return stat


def read_process_sample(proc_root, pid, expected_starttime):
    """Read one identity-checked process sample without retaining proc handles."""
    process_dir = Path(proc_root) / str(pid)
    stat = read_process_identity(process_dir, pid, expected_starttime)
    try:
        status = read_status(process_dir / "status")
    except (OSError, ValueError) as status_error:
        read_process_identity(process_dir, pid, expected_starttime)
        raise status_error
    pss, anonymous, pss_errno, pss_error = read_smaps_rollup(
        process_dir / "smaps_rollup")
    read_process_identity(process_dir, pid, expected_starttime)
    return {
        "pid": pid,
        "starttime": stat["starttime"],
        "vmrss_kib": status["VmRSS"],
        "rss_anon_kib": status["RssAnon"],
        "pss_kib": pss,
        "anonymous_kib": anonymous,
        "pss_errno": pss_errno,
        "pss_error": pss_error,
        "threads": status["Threads"],
        "utime_ticks": stat["utime_ticks"],
        "stime_ticks": stat["stime_ticks"],
    }


class PhaseReader:
    """Consume bounded, monotonic test-driver phase markers from one FIFO."""

    def __init__(self, path):
        """Open one pre-created FIFO for nonblocking read-only observation."""
        self._fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self._buffer = b""
        self._last_send_ns = None
        self._last_phase_index = None
        self.observed_phases = []
        self.latest = None

    def close(self):
        """Close the FIFO descriptor; repeated calls are harmless."""
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None

    def poll(self):
        """Consume all complete markers currently available and return the latest."""
        writer_closed = False
        while True:
            try:
                chunk = os.read(self._fd, MAX_PHASE_BUFFER_BYTES)
            except BlockingIOError:
                break
            if not chunk:
                writer_closed = True
                break
            self._buffer += chunk
            if len(self._buffer) > MAX_PHASE_BUFFER_BYTES:
                raise ValueError("phase FIFO partial-line buffer exceeded 4096 bytes")
        while b"\n" in self._buffer:
            raw, self._buffer = self._buffer.split(b"\n", 1)
            self._consume_line(raw.decode("utf-8"))
        if writer_closed and self._buffer:
            raise ValueError("phase FIFO closed with a partial marker")
        return self.latest

    def _consume_line(self, line):
        """Validate and store one ``send_ns<TAB>phase`` marker."""
        send_text, separator, phase = line.partition("\t")
        if not separator or phase not in VALID_PHASES:
            raise ValueError(f"invalid phase marker {line!r}")
        send_ns = int(send_text)
        if self._last_send_ns is not None and send_ns < self._last_send_ns:
            raise ValueError("phase send time moved backwards")
        phase_index = PHASE_ORDER.index(phase)
        if (self._last_phase_index is not None and
                phase_index < self._last_phase_index):
            raise ValueError("driver phase moved backwards")
        receive_ns = time.monotonic_ns()
        if send_ns > receive_ns:
            raise ValueError("phase send time is later than receive time")
        self._last_send_ns = send_ns
        self._last_phase_index = phase_index
        if phase not in self.observed_phases:
            self.observed_phases.append(phase)
        self.latest = {
            "driver_phase": phase,
            "phase_send_monotonic_ns": send_ns,
            "phase_receive_monotonic_ns": receive_ns,
        }

    def __enter__(self):
        """Return this reader for a managed FIFO lifetime."""
        return self

    def __exit__(self, _type, _value, _traceback):
        """Close the descriptor at the end of a managed FIFO lifetime."""
        self.close()


def quantile(values, probability):
    """Return one linearly interpolated quantile from a nonempty value sequence."""
    ordered = sorted(values)
    position = (len(ordered) - 1) * probability
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return float(ordered[lower])
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def slope_upper_95(points):
    """Return OLS slope and its normal-approximation 95% upper confidence bound."""
    if len(points) < 3:
        return None, None
    origin = points[0][0]
    xs = [(point[0] - origin) / 60.0 for point in points]
    ys = [point[1] for point in points]
    mean_x = statistics.fmean(xs)
    mean_y = statistics.fmean(ys)
    denominator = sum((value - mean_x) ** 2 for value in xs)
    if denominator == 0.0:
        return 0.0, 0.0
    slope = sum((x - mean_x) * (y - mean_y) for x, y in zip(xs, ys)) / denominator
    residual = sum((y - mean_y - slope * (x - mean_x)) ** 2
                   for x, y in zip(xs, ys))
    standard_error = math.sqrt(residual / (len(points) - 2) / denominator)
    return slope, slope + 1.96 * standard_error


def summarize_metric(samples, key, period_seconds, window_seconds, step_seconds):
    """Summarize one metric with bounded rolling and nonoverlapping windows."""
    points = [(sample["monotonic_ns"] / 1e9, sample[key])
              for sample in samples if sample.get(key) is not None]
    if not points:
        return None
    values = [point[1] for point in points]
    window_size = max(1, round(window_seconds / period_seconds))
    step_size = max(1, round(step_seconds / period_seconds))
    rolling_p99 = [quantile(values[index:index + window_size], 0.99)
                   for index in range(0, len(values) - window_size + 1, step_size)]
    nonoverlap = []
    for index in range(0, len(points) - window_size + 1, window_size):
        window = points[index:index + window_size]
        nonoverlap.append((window[len(window) // 2][0],
                           statistics.median(point[1] for point in window)))
    slope, slope_upper = slope_upper_95(nonoverlap)
    first_last = None
    if len(rolling_p99) >= 6:
        first_last = statistics.median(rolling_p99[-3:]) - statistics.median(
            rolling_p99[:3])
    return {
        "samples": len(values),
        "minimum": min(values),
        "maximum": max(values),
        "p50": quantile(values, 0.50),
        "p95": quantile(values, 0.95),
        "p99": quantile(values, 0.99),
        "rolling_p99_maximum": max(rolling_p99) if rolling_p99 else None,
        "nonoverlap_window_count": len(nonoverlap),
        "slope_kib_per_min": slope,
        "slope_upper_95_kib_per_min": slope_upper,
        "first_last_three_window_p99_delta_kib": first_last,
    }


def summarize_samples(samples, warmup_samples, period_seconds,
                      window_seconds, step_seconds):
    """Return bounded machine-readable RSS/PSS and process-count summaries."""
    evaluation = list(samples)[warmup_samples:]
    result = {
        "retained_samples": len(samples),
        "warmup_samples": min(warmup_samples, len(samples)),
        "evaluation_samples": len(evaluation),
    }
    for key in ["vmrss_kib", "pss_kib", "rss_anon_kib", "anonymous_kib"]:
        result[key] = summarize_metric(
            evaluation, key, period_seconds, window_seconds, step_seconds)
    for key in ["threads", "utime_ticks", "stime_ticks"]:
        values = [sample[key] for sample in evaluation]
        result[key] = {"minimum": min(values), "maximum": max(values)} if values else None
    return result


def summarize_pss_degradation(samples):
    """Return exact bounded errno/error fingerprints for unavailable PSS samples."""
    failures = {(sample.get("pss_errno"), sample.get("pss_error"))
                for sample in samples if sample.get("pss_errno") is not None}
    return {
        "readable_samples": sum(sample.get("pss_kib") is not None for sample in samples),
        "unavailable_samples": sum(sample.get("pss_kib") is None for sample in samples),
        "errors": [{"errno": number, "message": message}
                   for number, message in sorted(failures)],
    }
