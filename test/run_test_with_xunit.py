#!/usr/bin/env python
"""Run one command and write a catkin-compatible xUnit result.

Contract:
- The command after ``--`` is executed without a shell and its combined output
  is forwarded to the caller.
- Exactly one test case is written to ``--output``. A non-zero command status
  produces one failure and is returned by this wrapper.
- The parent result directory is created when needed.

Example:
  run_test_with_xunit.py --output result.xml --name core -- ./core_test

This wrapper does not retry, impose a timeout, start ROS, or combine unrelated
tests. Those policies remain with the registered test command.
"""

from __future__ import print_function

import argparse
import locale
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ElementTree


try:
    text_type = unicode
except NameError:
    text_type = str


def parse_arguments():
    """Parse the result path, case name, and command to execute."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--name", required=True)
    parser.add_argument("command", nargs=argparse.REMAINDER)
    arguments = parser.parse_args()
    if arguments.command[:1] == ["--"]:
        arguments.command = arguments.command[1:]
    if not arguments.command:
        parser.error("a command is required after --")
    return arguments


def decode_output(output):
    """Convert captured bytes to text without losing invalid byte sequences."""
    if isinstance(output, text_type):
        return output
    encoding = locale.getpreferredencoding(False) or "utf-8"
    return output.decode(encoding, "replace")


def run_command(command):
    """Run command and return its status, combined output, and elapsed time."""
    started = time.time()
    try:
        process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT)
        output = decode_output(process.communicate()[0])
        status = process.returncode
    except OSError as error:
        status = 127
        output = "Unable to execute test command: {0}\n".format(error)
    return status, output, time.time() - started


def write_result(path, name, status, output, elapsed):
    """Write one valid xUnit test suite for the completed command."""
    parent = os.path.dirname(os.path.abspath(path))
    if not os.path.isdir(parent):
        try:
            os.makedirs(parent)
        except OSError:
            if not os.path.isdir(parent):
                raise

    suite = ElementTree.Element(
        "testsuite",
        name="fast_lio",
        tests="1",
        failures="1" if status else "0",
        errors="0",
        time="{0:.6f}".format(elapsed))
    case = ElementTree.SubElement(
        suite,
        "testcase",
        classname="fast_lio",
        name=name,
        time="{0:.6f}".format(elapsed))
    if status:
        failure = ElementTree.SubElement(
            case,
            "failure",
            message="test command exited with status {0}".format(status),
            type="ProcessExit")
        failure.text = output
    system_output = ElementTree.SubElement(case, "system-out")
    system_output.text = output
    ElementTree.ElementTree(suite).write(
        path, encoding="utf-8", xml_declaration=True)


def main():
    """Run the requested test, emit xUnit, and preserve its exit status."""
    arguments = parse_arguments()
    status, output, elapsed = run_command(arguments.command)
    if output:
        sys.stdout.write(output)
        if not output.endswith("\n"):
            sys.stdout.write("\n")
    write_result(
        arguments.output,
        arguments.name,
        status,
        output,
        elapsed)
    return status


if __name__ == "__main__":
    sys.exit(main())
