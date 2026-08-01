#!/usr/bin/env python3
"""Verify the ROS 2 package consumes only the installed core contract.

Public interface: the ament CTest passes its build directory, isolated install
prefix, reviewed repository root, and external core prefix. The verifier checks
the configured package, compile commands, link command, and installed package
resources. It never starts ROS or mutates either prefix.

Boundary: this test validates discovery and install closure only. It does not
validate parameters, messages, output channels, numerical behavior, or launch
resources owned by later Phase 5 tasks.
"""

import argparse
import json
import sys
from pathlib import Path


PACKAGE = "fast_lio_ros2"


def require(condition, message):
    """Raise one concise package-boundary failure."""
    if not condition:
        raise AssertionError(message)


def resolved(path):
    """Return one normalized absolute path without requiring it to exist."""
    return path.expanduser().resolve()


def verify_cache(build_directory, core_prefix):
    """Verify CMake found fast_lio only below the supplied install prefix."""
    cache_path = build_directory / "CMakeCache.txt"
    require(cache_path.is_file(), "missing CMakeCache.txt")
    cache = cache_path.read_text(encoding="utf-8", errors="replace")
    expected = resolved(core_prefix / "lib/cmake/fast_lio")
    require("fast_lio_DIR:PATH={}".format(expected) in cache,
            "fast_lio_DIR is not the external core install")


def verify_compile_commands(build_directory, repository_root, core_prefix):
    """Reject source-core includes and require the installed public include."""
    commands_path = build_directory / "compile_commands.json"
    require(commands_path.is_file(), "missing compile_commands.json")
    commands = json.loads(commands_path.read_text(encoding="utf-8"))
    require(commands, "compile_commands.json is empty")
    command_text = "\n".join(entry["command"] for entry in commands)
    source_include = str(resolved(repository_root / "include"))
    source_core = str(resolved(repository_root / "src/core"))
    installed_include = str(resolved(core_prefix / "include"))
    require(source_include not in command_text,
            "ROS 2 target includes the source-tree public headers")
    require(source_core not in command_text,
            "ROS 2 target includes internal core sources")
    require(installed_include in command_text,
            "ROS 2 target does not include the installed core headers")


def verify_link(build_directory, repository_root, core_prefix):
    """Require the installed shared core and reject source/build core paths."""
    link_paths = sorted(build_directory.rglob("link.txt"))
    require(link_paths, "missing executable link command")
    link_text = "\n".join(
        path.read_text(encoding="utf-8", errors="replace")
        for path in link_paths)
    installed_core = str(resolved(core_prefix / "lib/libfast_lio_core.so"))
    require(installed_core in link_text,
            "executable does not link the installed fast_lio::core")
    require(str(resolved(repository_root / "src/core")) not in link_text,
            "executable links an internal core source path")
    require(str(resolved(repository_root / "build")) not in link_text,
            "executable links a repository build artifact")


def verify_install(install_prefix, repository_root):
    """Verify the executable, package resources, and license are installed."""
    required = (
        install_prefix / "lib/fast_lio_ros2/fastlio_mapping",
        install_prefix /
        "share/ament_index/resource_index/packages/fast_lio_ros2",
        install_prefix / "share/fast_lio_ros2/package.xml",
        install_prefix / "share/fast_lio_ros2/LICENSE",
        install_prefix / "share/fast_lio_ros2/config/mid360.yaml",
        install_prefix / "share/fast_lio_ros2/launch/mapping_mid360.launch.py",
        install_prefix / "share/fast_lio_ros2/launch/gdb_debug_example.launch.py",
        install_prefix / "share/fast_lio_ros2/rviz/loam_livox.rviz",
    )
    for path in required:
        require(path.is_file(), "missing installed package surface: {}".format(path))
    forbidden = (
        install_prefix / "share/fast_lio_ros2/msg/Pose6D.msg",
        install_prefix / "share/fast_lio_ros2/cmake/fast_lio_ros2-msg-extras.cmake",
    )
    for path in forbidden:
        require(not path.exists(), "unused ROS 1 message surface was recreated")
    require(
        (install_prefix / "share/fast_lio_ros2/LICENSE").read_bytes() ==
        (repository_root / "LICENSE").read_bytes(),
        "installed ROS 2 license differs from the repository license")


def verify_source_metadata(package_source, repository_root):
    """Verify package license/dependencies and reject boundary violations."""
    package_xml = (package_source / "package.xml").read_text(encoding="utf-8")
    ros1_package_xml = (repository_root / "package.xml").read_text(
        encoding="utf-8")
    cmake = (package_source / "CMakeLists.txt").read_text(encoding="utf-8")
    require("<license>GPLv2</license>" in package_xml,
            "ROS 2 package license is not GPLv2")
    require("<license>GPLv2</license>" in ros1_package_xml,
            "ROS 1 package license is not GPLv2")
    require("<depend>builtin_interfaces</depend>" in package_xml,
            "ROS 2 builtin_interfaces manifest dependency is missing")
    require("find_package(builtin_interfaces REQUIRED)" in cmake,
            "ROS 2 builtin_interfaces CMake dependency is missing")
    forbidden = ("catkin", "rosidl_default_generators", "add_subdirectory")
    combined = package_xml + "\n" + cmake
    for token in forbidden:
        require(token not in combined,
                "forbidden package-boundary token present: {}".format(token))


def parse_arguments():
    """Parse paths supplied by the package CTest registration."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--build-directory", required=True, type=Path)
    parser.add_argument("--install-prefix", required=True, type=Path)
    parser.add_argument("--repository-root", required=True, type=Path)
    parser.add_argument("--core-prefix", required=True, type=Path)
    parser.add_argument("--package-source", required=True, type=Path)
    return parser.parse_args()


def main():
    """Run the installed-consumer and package-resource checks."""
    arguments = parse_arguments()
    try:
        verify_cache(arguments.build_directory, arguments.core_prefix)
        verify_compile_commands(
            arguments.build_directory,
            arguments.repository_root,
            arguments.core_prefix)
        verify_link(
            arguments.build_directory,
            arguments.repository_root,
            arguments.core_prefix)
        verify_install(arguments.install_prefix, arguments.repository_root)
        verify_source_metadata(
            arguments.package_source, arguments.repository_root)
    except (AssertionError, KeyError, OSError, TypeError, ValueError) as error:
        print("ROS2 package boundary verification failed: {}".format(error),
              file=sys.stderr)
        return 1
    print("ROS2 package boundary verification passed: external core and minimal "
          "ament install")
    return 0


if __name__ == "__main__":
    sys.exit(main())
