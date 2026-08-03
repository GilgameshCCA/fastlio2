#!/usr/bin/env python3
"""Unit and process tests for the bounded phase-six memory monitor.

The suite exercises proc parsing, PSS degradation, FIFO marker ordering,
bounded storage, normal sampling, target disappearance, and PID identity
rejection. It uses only temporary files and short-lived local processes.
"""

import errno
import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from phase6_memory_monitor_lib import (
    MAX_SUMMARY_SAMPLES,
    PhaseReader,
    ProcessIdentityError,
    bounded_sample_buffer,
    parse_proc_stat,
    read_process_sample,
    read_smaps_rollup,
    summarize_samples,
)


TEST_DIR = Path(__file__).resolve().parent
MONITOR = TEST_DIR / "monitor_process_memory.py"


def process_starttime(pid):
    """Return one live process starttime through the production parser."""
    return parse_proc_stat(Path(f"/proc/{pid}/stat").read_text(encoding="utf-8"))[
        "starttime"]


class MonitorTest(unittest.TestCase):
    """Verify bounded monitor behavior without observing unrelated processes."""

    def monitor_command(self, pid, root, *extra):
        """Build one explicit monitor command rooted in a temporary directory."""
        return [
            sys.executable, str(MONITOR), "--pid", str(pid),
            "--samples-jsonl", str(root / "samples.jsonl"),
            "--summary-json", str(root / "summary.json"),
            "--sample-period-ms", "5", "--warmup-samples", "1",
            "--window-seconds", "0.01", "--step-seconds", "0.005",
            *extra,
        ]

    def test_reads_only_the_requested_identity(self):
        """A self sample contains the frozen identity and required fields."""
        pid = os.getpid()
        starttime = process_starttime(pid)
        sample = read_process_sample(Path("/proc"), pid, starttime)
        self.assertEqual(sample["starttime"], starttime)
        self.assertGreater(sample["vmrss_kib"], 0)
        self.assertGreaterEqual(sample["threads"], 1)

    def test_sample_rejects_a_reused_pid_identity(self):
        """Every sample rejects a changed starttime before reading replacement data."""
        pid = os.getpid()
        with self.assertRaises(ProcessIdentityError):
            read_process_sample(Path("/proc"), pid, process_starttime(pid) + 1)

    def test_smaps_permission_failure_keeps_exact_errno(self):
        """An unreadable PSS source degrades with errno instead of inventing PSS."""
        if os.geteuid() == 0:
            self.skipTest("root bypasses file mode permission checks")
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "smaps_rollup"
            path.write_text("Pss: 1 kB\nAnonymous: 1 kB\n", encoding="utf-8")
            path.chmod(0)
            try:
                pss, anonymous, error_number, _message = read_smaps_rollup(path)
            finally:
                path.chmod(0o600)
            self.assertIsNone(pss)
            self.assertIsNone(anonymous)
            self.assertEqual(error_number, errno.EACCES)

    def test_phase_reader_preserves_send_and_receive_times(self):
        """FIFO markers remain external, ordered driver-boundary observations."""
        with tempfile.TemporaryDirectory() as temporary:
            fifo = Path(temporary) / "phase.fifo"
            os.mkfifo(fifo)
            with PhaseReader(fifo) as reader:
                writer = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
                try:
                    first = time.monotonic_ns()
                    os.write(writer, f"{first}\twarmup\n{first + 1}\tevaluate\n".encode())
                    marker = reader.poll()
                finally:
                    os.close(writer)
            self.assertEqual(marker["driver_phase"], "evaluate")
            self.assertEqual(marker["phase_send_monotonic_ns"], first + 1)
            self.assertGreaterEqual(marker["phase_receive_monotonic_ns"], first)
            self.assertEqual(reader.observed_phases, ["warmup", "evaluate"])

    def test_phase_reader_rejects_a_malformed_producer_marker(self):
        """Malformed producer input closes with an error instead of stale phase data."""
        with tempfile.TemporaryDirectory() as temporary:
            fifo = Path(temporary) / "phase.fifo"
            os.mkfifo(fifo)
            with PhaseReader(fifo) as reader:
                writer = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
                try:
                    os.write(writer, b"not-a-marker\n")
                    with self.assertRaises(ValueError):
                        reader.poll()
                finally:
                    os.close(writer)

    def test_phase_reader_rejects_a_phase_regression(self):
        """A producer cannot move from a later frozen phase back to an earlier one."""
        with tempfile.TemporaryDirectory() as temporary:
            fifo = Path(temporary) / "phase.fifo"
            os.mkfifo(fifo)
            with PhaseReader(fifo) as reader:
                writer = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
                try:
                    first = time.monotonic_ns()
                    os.write(writer, f"{first}\tevaluate\n".encode())
                    reader.poll()
                    os.write(writer, f"{first + 1}\twarmup\n".encode())
                    with self.assertRaises(ValueError):
                        reader.poll()
                finally:
                    os.close(writer)

    def test_phase_reader_rejects_a_future_send_time(self):
        """A same-host driver marker cannot claim a send later than its receipt."""
        with tempfile.TemporaryDirectory() as temporary:
            fifo = Path(temporary) / "phase.fifo"
            os.mkfifo(fifo)
            with PhaseReader(fifo) as reader:
                writer = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
                try:
                    future = time.monotonic_ns() + 1_000_000_000
                    os.write(writer, f"{future}\twarmup\n".encode())
                    with self.assertRaises(ValueError):
                        reader.poll()
                finally:
                    os.close(writer)

    def test_phase_reader_rejects_a_partial_marker_at_close(self):
        """A producer close cannot turn an unterminated fragment into stale state."""
        with tempfile.TemporaryDirectory() as temporary:
            fifo = Path(temporary) / "phase.fifo"
            os.mkfifo(fifo)
            with PhaseReader(fifo) as reader:
                writer = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
                os.write(writer, f"{time.monotonic_ns()}\twarmup".encode())
                os.close(writer)
                with self.assertRaises(ValueError):
                    reader.poll()

    def test_summary_storage_never_grows_past_4096(self):
        """Appending beyond the contract capacity evicts instead of growing."""
        samples = bounded_sample_buffer()
        for index in range(MAX_SUMMARY_SAMPLES + 17):
            samples.append(index)
        self.assertEqual(len(samples), MAX_SUMMARY_SAMPLES)
        self.assertEqual(samples[0], 17)

    def test_summary_reports_quantiles_trend_and_first_last_delta(self):
        """Synthetic bounded samples exercise every required summary statistic."""
        samples = bounded_sample_buffer()
        for index in range(30):
            samples.append({
                "monotonic_ns": index * 200_000_000,
                "vmrss_kib": 1000 + index,
                "pss_kib": 900 + index,
                "rss_anon_kib": 800 + index,
                "anonymous_kib": 700 + index,
                "threads": 2,
                "utime_ticks": index,
                "stime_ticks": index // 2,
            })
        summary = summarize_samples(samples, 0, 0.2, 1.0, 0.2)
        rss = summary["vmrss_kib"]
        self.assertEqual(rss["nonoverlap_window_count"], 6)
        self.assertIsNotNone(rss["slope_upper_95_kib_per_min"])
        self.assertIsNotNone(rss["first_last_three_window_p99_delta_kib"])
        self.assertGreater(rss["p99"], rss["p50"])

    def test_cli_streams_samples_and_machine_readable_summary(self):
        """A bounded run emits JSONL and a complete successful summary."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            command = self.monitor_command(os.getpid(), root, "--max-samples", "5")
            result = subprocess.run(command, text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stderr)
            lines = (root / "samples.jsonl").read_text(encoding="utf-8").splitlines()
            summary = json.loads((root / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(len(lines), 5)
            self.assertEqual(summary["total_samples"], 5)
            self.assertEqual(summary["exit"]["reason"], "max_samples")
            self.assertTrue(summary["summary_valid"])
            self.assertEqual(summary["pss_degradation"]["unavailable_samples"], 0)
            self.assertTrue(summary["driver_phase_is_external_input_boundary"])

    def test_cli_rejects_initial_identity_mismatch(self):
        """A mismatched expected starttime fails before output files are opened."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            expected = process_starttime(os.getpid()) + 1
            command = self.monitor_command(
                os.getpid(), root, "--expected-starttime", str(expected),
                "--max-samples", "1")
            result = subprocess.run(command, text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 2)
            self.assertFalse((root / "samples.jsonl").exists())

    def test_cli_closes_when_a_reaped_target_exits(self):
        """A disappeared target produces a closed success summary, not PID reuse."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            owner = subprocess.Popen(
                ["bash", "-c", "sleep 0.08 & child=$!; echo $child; wait $child"],
                stdout=subprocess.PIPE, text=True)
            target_pid = int(owner.stdout.readline().strip())
            owner.stdout.close()
            command = self.monitor_command(
                target_pid, root, "--max-samples", "100")
            result = subprocess.run(
                command, text=True, capture_output=True, check=False)
            owner.wait(timeout=2)
            self.assertEqual(result.returncode, 0, result.stderr)
            summary = json.loads(
                (root / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["exit"]["reason"], "target_exited")
            self.assertGreater(summary["total_samples"], 0)

    def test_cli_closes_when_an_unreaped_target_becomes_zombie(self):
        """A zombie with no RSS fields is a completed target, not bad proc data."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            owner = subprocess.Popen(
                [sys.executable, "-c",
                 "import os,time; p=os.fork(); "
                 "(time.sleep(0.08), os._exit(0)) if p == 0 else "
                 "(print(p, flush=True), time.sleep(0.25), os.waitpid(p, 0))"],
                stdout=subprocess.PIPE, text=True)
            target_pid = int(owner.stdout.readline().strip())
            owner.stdout.close()
            command = self.monitor_command(
                target_pid, root, "--max-samples", "100")
            result = subprocess.run(
                command, text=True, capture_output=True, check=False)
            owner.wait(timeout=2)
            self.assertEqual(result.returncode, 0, result.stderr)
            summary = json.loads(
                (root / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(summary["exit"]["reason"], "target_exited")
            self.assertTrue(summary["summary_valid"])


if __name__ == "__main__":
    unittest.main()
