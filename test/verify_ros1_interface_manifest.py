#!/usr/bin/env python3
"""Validate the reviewed phase-2 ROS 1 interface baseline.

Public interface: run this script with ``--build-directory`` pointing at the
Catkin package build directory. It verifies the canonical JSON, the reviewed
legacy source state, Pose6D identity, and Catkin's generated install plan.

This legacy-only guard intentionally does not parse C++ semantics. Production
code remains byte-for-byte pinned to the reviewed phase-2 start commit except
for the exact task-1.2 D2-6 stabilization patch. Later refactoring must compare
its final interface to this canonical manifest rather than importing this
guard from production code.
"""

import argparse
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Sequence, Tuple


REPOSITORY = Path(__file__).resolve().parents[1]
MANIFEST_PATH = (
    REPOSITORY / "test/data/sensor_frontend/ros1_interface_manifest.json")
PHASE2_START_HEAD = "30bb2fc16b3a0c13863c35e561ddcaaa32b67a84"
D2_6_STABILIZATION_PATH = "src/IMU_Processing.hpp"
D2_6_BASELINE_SHA256 = (
    "798c57447f296ab3b366d8f458c5a13cc567e91cbba89ac3b53d9b4bcc22a27f")
D2_6_SOURCE_SHA256 = (
    "8010c6c92dbfb4c4db80e5d533ffb7232d8454c26e8287aa24037f25edac7727")
D2_6_PATCH_SHA256 = (
    "86e4b700fb4a83b9b8a8ad0c4b7f9c6a96439dc092b757ad4c1b7d7b3d161c8f")

EXPECTED_COUNTS = {
    "nodes": 1,
    "parameters": 32,
    "topics": 8,
    "published_data": 4,
    "dynamic_transforms": 1,
    "static_transforms": 0,
    "services": 0,
    "actions": 0,
    "logs": 10,
    "launch_entries": 2,
    "files": 10,
    "messages": 1,
    "install_surfaces": 14,
}
UNIQUE_FIELDS = {
    "nodes": ("package", "executable", "default_name"),
    "parameters": ("name",),
    "topics": ("direction", "default_name"),
    "published_data": ("topic",),
    "dynamic_transforms": ("parent", "child"),
    "logs": ("event",),
    "launch_entries": ("file",),
    "files": ("path",),
    "messages": ("name",),
    "install_surfaces": ("logical_path",),
}
TOPICS = {
    ("subscribe", "/livox/lidar", "livox_ros_driver/CustomMsg", 200000),
    ("subscribe", "/livox/imu", "sensor_msgs/Imu", 200000),
    ("publish", "/cloud_registered", "sensor_msgs/PointCloud2", 100000),
    ("publish", "/cloud_registered_body", "sensor_msgs/PointCloud2", 100000),
    ("publish", "/cloud_effected", "sensor_msgs/PointCloud2", 100000),
    ("publish", "/Laser_map", "sensor_msgs/PointCloud2", 100000),
    ("publish", "/Odometry", "nav_msgs/Odometry", 100000),
    ("publish", "/path", "nav_msgs/Path", 100000),
}
INSTALL_PATHS = {
    "lib/fast_lio/fastlio_mapping",
    "lib/libfast_lio_core_preprocess.a",
    "include/fast_lio/core/*.hpp",
    "share/fast_lio/config",
    "share/fast_lio/launch",
    "share/fast_lio/rviz_cfg",
    "share/fast_lio/package.xml",
    "share/fast_lio/msg/Pose6D.msg",
    "lib/pkgconfig/fast_lio.pc",
    "share/fast_lio/cmake/fast_lioConfig.cmake",
    "share/fast_lio/cmake/fast_lioConfig-version.cmake",
    "share/fast_lio/cmake/fast_lio-msg-paths.cmake",
    "share/fast_lio/cmake/fast_lio-msg-extras.cmake",
    "fast_lio/Pose6D",
}
INSTALL_MAPPINGS = (
    ("lib", "libfast_lio_core_preprocess.a"),
    ("include/fast_lio", "fast_lio/"),
    ("share/fast_lio/msg", "Pose6D.msg"),
    ("share/fast_lio/cmake", "fast_lio-msg-paths.cmake"),
    ("lib/pkgconfig", "fast_lio.pc"),
    ("share/fast_lio/cmake", "fast_lio-msg-extras.cmake"),
    ("share/fast_lio/cmake", "fast_lioConfig.cmake"),
    ("share/fast_lio/cmake", "fast_lioConfig-version.cmake"),
    ("share/fast_lio", "package.xml"),
    ("lib/fast_lio", "fastlio_mapping"),
    ("share/fast_lio", "config"),
    ("share/fast_lio", "launch"),
    ("share/fast_lio", "rviz_cfg"),
)


def require(condition: bool, message: str) -> None:
    """Raise one concise contract failure."""
    if not condition:
        raise AssertionError(message)


def unique_object(pairs: List[Tuple[str, Any]]) -> Dict[str, Any]:
    """Reject duplicate JSON object keys while loading the manifest."""
    result: Dict[str, Any] = {}
    for key, value in pairs:
        require(key not in result, f"duplicate JSON key: {key}")
        result[key] = value
    return result


def load_manifest() -> Dict[str, Any]:
    """Load the canonical manifest and reject duplicate keys."""
    with MANIFEST_PATH.open(encoding="utf-8") as stream:
        manifest = json.load(stream, object_pairs_hook=unique_object)
    require(type(manifest) is dict, "manifest root must be an object")
    return manifest


def index_unique(
    records: Sequence[Dict[str, Any]],
    fields: Sequence[str],
    section: str,
) -> Dict[Tuple[Any, ...], Dict[str, Any]]:
    """Index a manifest section and reject duplicate stable record keys."""
    indexed: Dict[Tuple[Any, ...], Dict[str, Any]] = {}
    for record in records:
        require(type(record) is dict, f"{section} record must be an object")
        key = tuple(record[field] for field in fields)
        require(key not in indexed, f"duplicate {section} record: {key!r}")
        indexed[key] = record
    return indexed


def validate_parameter(record: Dict[str, Any]) -> None:
    """Check parameter values without conflating JSON booleans and numbers."""
    parameter_type = record["type"]
    values = (record["code_default"], record["mapping_launch_value"])
    validators = {
        "bool": lambda value: type(value) is bool,
        "int": lambda value: type(value) is int,
        "float": lambda value: type(value) is float,
        "double": lambda value: type(value) is float,
        "string": lambda value: type(value) is str,
        "double_array": lambda value: (
            type(value) is list
            and all(type(item) is float for item in value)),
    }
    require(parameter_type in validators,
            f"unsupported parameter type: {parameter_type}")
    for value in values:
        require(
            validators[parameter_type](value),
            f"{record['name']} value {value!r} is not {parameter_type}")
    require(type(record["unit"]) is str and bool(record["unit"]),
            f"{record['name']} lacks a unit")


def verify_manifest_shape(manifest: Dict[str, Any]) -> None:
    """Verify schema, inventory counts, unique keys, and approved D2-9."""
    expected_top_level = {
        "schema_version", "legacy_source_commit", "scope", *EXPECTED_COUNTS}
    require(set(manifest) == expected_top_level,
            "manifest top-level fields differ")
    require(
        type(manifest["schema_version"]) is int
        and manifest["schema_version"] == 1,
        "schema_version must be integer 1")
    require(manifest["legacy_source_commit"] == PHASE2_START_HEAD,
            "legacy source commit differs")

    scope = manifest["scope"]
    require(scope["package"] == "fast_lio", "scope package differs")
    require(scope["package_version"] == "0.0.0",
            "scope package version differs")
    require(
        type(scope["ros_major"]) is int and scope["ros_major"] == 1,
        "scope ROS major differs")
    require(scope["application_interfaces_only"] is True,
            "scope must remain application-only")
    require(
        scope["logs_inventory"]
        == "selected_compatibility_events_not_exhaustive",
        "log inventory scope differs")
    require(
        scope["install_inventory"]
        == "logical_surfaces_with_generated_message_bindings_"
        "grouped_by_message_type",
        "install inventory scope differs")

    indexes: Dict[str, Dict[Tuple[Any, ...], Dict[str, Any]]] = {}
    for section, count in EXPECTED_COUNTS.items():
        records = manifest[section]
        require(type(records) is list, f"{section} must be a list")
        require(len(records) == count, f"{section} count differs")
        if section in UNIQUE_FIELDS:
            indexes[section] = index_unique(
                records, UNIQUE_FIELDS[section], section)
    for parameter in manifest["parameters"]:
        validate_parameter(parameter)

    actual_topics = {
        (record["direction"], record["default_name"],
         record["type"], record["queue_size"])
        for record in manifest["topics"]
    }
    require(actual_topics == TOPICS, "topic graph differs")
    require(
        {record["logical_path"] for record in manifest["install_surfaces"]}
        == INSTALL_PATHS,
        "install surface inventory differs")

    imu_file = indexes["files"][("Log/imu.txt",)]
    require(imu_file["legacy"] == {
        "creation": "after_imu_initialization", "content": "empty"},
        "legacy imu.txt behavior differs")
    require(imu_file["phase2"] == {"creation": "never"},
            "D2-9 target differs")
    require(imu_file["compatibility"] == "remove"
            and imu_file["decision"] == "D2-9",
            "D2-9 identity differs")


def verify_legacy_tree() -> None:
    """Allow only the reviewed D2-6 stabilization in the legacy source tree."""
    protected_paths = (
        "src", "include", "launch", "config", "package.xml", "msg")
    result = subprocess.run(
        [
            "git", "diff", "--quiet", PHASE2_START_HEAD, "--",
            *protected_paths,
            f":(exclude){D2_6_STABILIZATION_PATH}",
        ],
        cwd=REPOSITORY)
    require(result.returncode == 0,
            "legacy production tree has a non-D2-6 difference")
    untracked = subprocess.run(
        [
            "git", "ls-files", "--others", "--exclude-standard", "--",
            *protected_paths,
        ],
        cwd=REPOSITORY, check=True, capture_output=True, text=True)
    require(not untracked.stdout.strip(),
            "legacy production tree contains untracked files")

    baseline_source = subprocess.run(
        [
            "git", "show",
            f"{PHASE2_START_HEAD}:{D2_6_STABILIZATION_PATH}",
        ],
        cwd=REPOSITORY, check=True, capture_output=True).stdout
    require(
        hashlib.sha256(baseline_source).hexdigest()
        == D2_6_BASELINE_SHA256,
        "D2-6 baseline source identity differs")

    stabilized_path = REPOSITORY / D2_6_STABILIZATION_PATH
    require(stabilized_path.is_file(), "D2-6 stabilized source is missing")
    require(
        hashlib.sha256(stabilized_path.read_bytes()).hexdigest()
        == D2_6_SOURCE_SHA256,
        "D2-6 stabilized source identity differs")

    patch = subprocess.run(
        [
            "git", "--no-pager", "diff", "--no-ext-diff", "--no-textconv",
            "--no-color", "--binary", "--full-index", "--src-prefix=a/",
            "--dst-prefix=b/", PHASE2_START_HEAD, "--",
            D2_6_STABILIZATION_PATH,
        ],
        cwd=REPOSITORY, check=True, capture_output=True).stdout
    require(
        hashlib.sha256(patch).hexdigest() == D2_6_PATCH_SHA256,
        "D2-6 stabilization patch differs")

    index_entry = subprocess.run(
        ["git", "ls-files", "--stage", "--", D2_6_STABILIZATION_PATH],
        cwd=REPOSITORY, check=True, capture_output=True,
        text=True).stdout.strip()
    require(index_entry.startswith("100644 "),
            "D2-6 stabilized source mode differs")


def verify_pose6d(manifest: Dict[str, Any]) -> None:
    """Verify ROS resolves this checkout and exposes the recorded Pose6D MD5."""
    package = subprocess.run(
        ["rospack", "find", "fast_lio"], check=True,
        capture_output=True, text=True).stdout.strip()
    require(Path(package).resolve() == REPOSITORY.resolve(),
            f"rospack resolved another fast_lio: {package}")
    md5 = subprocess.run(
        ["rosmsg", "md5", "fast_lio/Pose6D"], check=True,
        capture_output=True, text=True).stdout.strip()
    require(re.fullmatch(r"[0-9a-f]{32}", md5) is not None,
            "rosmsg returned an invalid MD5")
    require(manifest["messages"][0]["name"] == "fast_lio/Pose6D",
            "Pose6D message name differs")
    require(manifest["messages"][0]["md5"] == md5,
            "Pose6D manifest MD5 differs")


def require_install_mapping(
    install_plan: str,
    destination: str,
    source_name: str,
) -> None:
    """Require one logical mapping in Catkin's generated install script."""
    pattern = re.compile(
        r'file\(INSTALL DESTINATION "\$\{CMAKE_INSTALL_PREFIX\}/'
        + re.escape(destination)
        + r'" TYPE [A-Z_]+ FILES(?P<files>.*?)\)',
        re.DOTALL)
    matches = [
        match.group("files")
        for match in pattern.finditer(install_plan)
        if f'/{source_name}"' in match.group("files")
    ]
    require(len(matches) == 1,
            f"install mapping differs: {destination}/{source_name}")


def verify_install_plan(build_directory: Path) -> None:
    """Verify physical install mappings behind the logical manifest records."""
    plan_path = build_directory / "cmake_install.cmake"
    require(plan_path.is_file(), f"missing install plan: {plan_path}")
    plan = plan_path.read_text(encoding="utf-8")
    for destination, source_name in INSTALL_MAPPINGS:
        require_install_mapping(plan, destination, source_name)
    headers = sorted(
        path.name
        for path in (REPOSITORY / "include/fast_lio/core").glob("*.hpp"))
    require(headers == ["mid360_preprocessor.hpp", "sensor_data.hpp"],
            "public core header inventory differs")


def parse_arguments() -> argparse.Namespace:
    """Parse the Catkin package build directory."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--build-directory", required=True, type=Path)
    return parser.parse_args()


def main() -> int:
    """Run all checks and return an xUnit-wrapper-friendly status."""
    arguments = parse_arguments()
    try:
        manifest = load_manifest()
        verify_manifest_shape(manifest)
        verify_legacy_tree()
        verify_pose6d(manifest)
        verify_install_plan(arguments.build_directory.resolve())
    except (
        AssertionError, KeyError, OSError, subprocess.CalledProcessError,
        ValueError,
    ) as error:
        print(f"ROS1 interface manifest verification failed: {error}",
              file=sys.stderr)
        return 1
    digest = hashlib.sha256(MANIFEST_PATH.read_bytes()).hexdigest()[:12]
    print(
        "ROS1 interface manifest verification passed: "
        f"32 parameters, 8 topics, digest {digest}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
