#!/usr/bin/env python3
"""Compile the Phase 5 session-relative time public-contract red test."""

import argparse
import os
import shlex
import subprocess
import sys
from pathlib import Path


REPOSITORY = Path(__file__).resolve().parents[1]
TEST_SOURCE = REPOSITORY / "test/ros2_adapter_core_session_time_contract_test.cpp"
FIELD_NAME = "session_relative_lidar_begin_time_seconds"


def pcl_compile_flags():
    """Return Debian PCL/Eigen include flags used by the baseline core build."""
    pcl_directories = sorted(Path("/usr/include").glob("pcl-*"))
    if not pcl_directories:
        raise OSError("no /usr/include/pcl-* directory found")
    return ["-I/usr/include/eigen3", "-I{}".format(pcl_directories[-1])]


def compile_contract():
    """Run one syntax-only compilation and return its completed process."""
    compiler = shlex.split(os.environ.get("CXX", "c++"))
    command = compiler + [
        "-std=c++17",
        "-fsyntax-only",
        "-I{}".format(REPOSITORY / "include"),
    ] + pcl_compile_flags() + [str(TEST_SOURCE)]
    return subprocess.run(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        universal_newlines=True,
    )


def parse_arguments():
    """Parse the explicit expected-red checkpoint mode."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--expect-missing-contract", action="store_true")
    return parser.parse_args()


def main():
    """Expose a red default test and a green expected-red checkpoint harness."""
    arguments = parse_arguments()
    try:
        result = compile_contract()
    except (OSError, subprocess.CalledProcessError) as error:
        print("Core session-time contract harness failed: {}".format(error),
              file=sys.stderr)
        return 1
    output = result.stdout + result.stderr
    if arguments.expect_missing_contract:
        missing_member = (
            result.returncode != 0 and FIELD_NAME in output and
            ("has no member" in output or "no member named" in output))
        if not missing_member:
            print("Expected missing core session-time field was not the precise "
                  "compile failure:\n{}".format(output), file=sys.stderr)
            return 1
        print("Expected core contract red state confirmed: FrameResult lacks {}".format(
            FIELD_NAME))
        return 0
    if result.returncode != 0:
        print("Core session-time contract verification failed:\n{}".format(output),
              file=sys.stderr)
        return result.returncode
    print("Core session-time contract verification passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
