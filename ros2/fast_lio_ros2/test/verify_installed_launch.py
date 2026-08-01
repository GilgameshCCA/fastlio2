#!/usr/bin/env python3
"""Start and stop the installed mapping launch without RViz.

Public interface: CTest provides the isolated install prefix. The test starts
`ros2 launch`, requires the installed node to remain alive, sends SIGINT to the
launch process group, and verifies the child reports a clean exit.

Boundary: this is a no-input lifecycle smoke test. It does not launch Driver2,
RViz, a component container, or make graph/data-path claims owned by task 5.
"""

import argparse
import os
import signal
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path


def require(condition, message):
    """Raise one concise installed-launch failure."""
    if not condition:
        raise AssertionError(message)


def parse_arguments():
    """Parse the package install prefix supplied by CTest."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--install-prefix", required=True, type=Path)
    return parser.parse_args()


def launch_environment(install_prefix, log_directory):
    """Prepend the tested install to the inherited ament resource path."""
    environment = os.environ.copy()
    inherited = environment.get("AMENT_PREFIX_PATH", "")
    prefixes = [str(install_prefix)]
    if inherited:
        prefixes.append(inherited)
    environment["AMENT_PREFIX_PATH"] = os.pathsep.join(prefixes)
    environment["ROS_LOG_DIR"] = str(log_directory)
    environment["ROS_HOME"] = str(log_directory)
    return environment


def ros2_command():
    """Resolve ros2 beside the configured Python when PATH is intentionally clean."""
    discovered = shutil.which("ros2")
    if discovered:
        return discovered
    adjacent = Path(sys.executable).with_name("ros2")
    require(adjacent.is_file(), "ros2 command is unavailable")
    return str(adjacent)


def main():
    """Run one bounded installed launch/start/SIGINT/clean-exit cycle."""
    arguments = parse_arguments()
    process = None
    try:
        with tempfile.TemporaryDirectory(prefix="fast_lio_launch_") as log_dir:
            process = subprocess.Popen(
                [
                    ros2_command(), "launch", "fast_lio_ros2",
                    "mapping_mid360.launch.py", "rviz:=false",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                start_new_session=True,
                env=launch_environment(arguments.install_prefix, Path(log_dir)),
            )
            time.sleep(1.0)
            require(process.poll() is None, "installed node exited before SIGINT")
            os.killpg(process.pid, signal.SIGINT)
            output, _ = process.communicate(timeout=10)
            require(process.returncode == 0,
                    "installed launch exit {}:\n{}".format(
                        process.returncode, output))
            require("process started with pid" in output,
                    "installed node did not start")
            require("process has finished cleanly" in output,
                    "installed node did not report a clean exit")
    except (AssertionError, OSError, subprocess.SubprocessError) as error:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGKILL)
            process.communicate(timeout=2)
        print("installed launch verification failed: {}".format(error),
              file=sys.stderr)
        return 1
    print("installed launch verification passed: start, SIGINT, clean exit")
    return 0


if __name__ == "__main__":
    sys.exit(main())
