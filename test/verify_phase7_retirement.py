#!/usr/bin/env python3
"""Verify the final ROS 1 retirement boundary with static repository checks."""

import argparse
import re
import sys
from pathlib import Path


ABSENT_PATHS = (
    "src/laserMapping.cpp",
    "src/ros1",
    "include/common_lib.h",
    "include/matplotlibcpp.h",
    "package.xml",
    "config",
    "launch",
    "msg",
    "rviz_cfg",
    "PCD/1",
    "test/runtime_paths_test.cpp",
    "test/mid360_message_adapter_test.cpp",
    "test/imu_message_adapter_test.cpp",
    "test/mapping_result_adapter_test.cpp",
    "test/ros1_frontend_combination_test.cpp",
    "test/ros1_frontend_combination_test.hpp",
    "test/ros1_frontend_combination_test_support.cpp",
    "test/ros1_frontend_combination_test_support.hpp",
    "test/ros1_frontend_coordinator_test.cpp",
    "test/ros1_frontend_coordinator_test.hpp",
    "test/ros1_frontend_pipeline_test.cpp",
    "test/ros1_node_startup_test.sh",
    "test/run_runtime_paths_and_interface_guard.sh",
    "test/run_test_with_xunit.py",
    "test/verify_ros1_interface_manifest.py",
)
CXX_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx"}
ROOT_BUILD_PATTERNS = (
    r"\bFAST_LIO_BUILD_ROS1\b",
    r"\bcatkin\b",
    r"\broscpp\b",
    r"\brospy\b",
    r"\blivox_ros_driver(?!2)\b",
    r"\bPose6D\b",
    r"\blaserMapping\b",
    r"src/ros1",
)
ROS1_CODE_PATTERNS = (
    r"\bcatkin\b",
    r"\broscpp\b",
    r"\brospy\b",
    r"\bros::",
    r"livox_ros_driver/",
    r"#\s*include\s*[<\"](?:nav_msgs|sensor_msgs|geometry_msgs|std_msgs|tf)/",
    r"(?:nav_msgs|sensor_msgs|geometry_msgs|std_msgs|tf)::(?!msg::)",
)
ROS2_CODE_PATTERNS = (
    r"\bcatkin\b",
    r"\broscpp\b",
    r"\brospy\b",
    r"\bros::",
    r"livox_ros_driver/",
    r"#\s*include\s*[<\"](?:nav_msgs|sensor_msgs|geometry_msgs|std_msgs)/(?!msg/)",
    r"#\s*include\s*[<\"]tf/",
    r"(?:nav_msgs|sensor_msgs|geometry_msgs|std_msgs|tf)::(?!msg::)",
)


def require(condition, message):
    """Raise one concise retirement-boundary failure."""
    if not condition:
        raise AssertionError(message)


def files_below(root, relative, suffixes=None):
    """Return sorted regular files at one path or below one directory."""
    path = root / relative
    require(path.exists(), "missing scan path: {}".format(relative))
    paths = [path] if path.is_file() else list(path.rglob("*"))
    return sorted(
        item for item in paths
        if item.is_file() and (suffixes is None or item.suffix in suffixes))


def require_patterns_absent(paths, patterns, root):
    """Reject the first forbidden token found in the supplied files."""
    for path in paths:
        text = path.read_text(encoding="utf-8", errors="replace")
        for pattern in patterns:
            require(not re.search(pattern, text),
                    "forbidden token {} in {}".format(
                        pattern, path.relative_to(root)))


def verify_absent_paths(root):
    """Require every retired production, resource, and test path to be absent."""
    for relative in ABSENT_PATHS:
        require(not (root / relative).exists(),
                "retired path still exists: {}".format(relative))


def verify_build_and_production_sources(root):
    """Scan root build, all core sources, and ROS 2 production surfaces."""
    root_build = files_below(root, "CMakeLists.txt")
    root_build += files_below(root, "cmake")
    require_patterns_absent(root_build, ROOT_BUILD_PATTERNS, root)

    core_sources = files_below(root, "src", CXX_SUFFIXES)
    core_sources += files_below(root, "include", CXX_SUFFIXES)
    require_patterns_absent(core_sources, ROS1_CODE_PATTERNS, root)

    ros2_sources = []
    for relative in (
            "ros2/fast_lio_ros2/CMakeLists.txt",
            "ros2/fast_lio_ros2/package.xml",
            "ros2/fast_lio_ros2/src",
            "ros2/fast_lio_ros2/config",
            "ros2/fast_lio_ros2/launch",
            "ros2/fast_lio_ros2/rviz"):
        ros2_sources += files_below(root, relative)
    require_patterns_absent(ros2_sources, ROS2_CODE_PATTERNS, root)


def verify_direct_closure_scripts(root):
    """Require the three modified boundary scripts to avoid retired inputs."""
    install = (root / "test/verify_core_install.cmake").read_text(encoding="utf-8")
    resources = (root / "ros2/fast_lio_ros2/test/verify_resources.py").read_text(
        encoding="utf-8")
    package = (root / "ros2/fast_lio_ros2/test/verify_package_boundary.py").read_text(
        encoding="utf-8")
    require("FAST_LIO_BUILD_ROS1" not in install,
            "core install test still passes the ROS 1 option")
    for token in ("ROS1_HASHES", "verify_ros1_unchanged", "rviz_cfg/"):
        require(token not in resources,
                "resource test still reads root ROS 1 data: {}".format(token))
    require('repository_root / "package.xml"' not in package,
            "package boundary still reads the root ROS 1 manifest")


def parse_arguments():
    """Parse the repository root supplied by the fixed V7-1 command."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-root", required=True, type=Path)
    return parser.parse_args()


def main():
    """Run the frozen Phase 7 retirement checks."""
    root = parse_arguments().source_root.resolve()
    try:
        verify_absent_paths(root)
        verify_build_and_production_sources(root)
        verify_direct_closure_scripts(root)
    except (AssertionError, OSError, UnicodeError) as error:
        print("Phase 7 ROS 1 retirement boundary failed: {}".format(error),
              file=sys.stderr)
        return 1
    print("Phase 7 ROS 1 retirement boundary passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
