#!/usr/bin/env python3
"""Validate the phase-3 ROS 1 adapter against its frozen interface baseline.

Public interface: run this script with ``--build-directory`` pointing at the
Catkin package build directory. It keeps the task-1.5 canonical JSON immutable,
extracts the final source-facing interface, verifies the phase-3 synchronous
mapping adapter boundary, and checks Catkin's generated install plan. D2-4 and
D2-9 remain the only phase-2 interface decisions. D3-11 deliberately changes
only Odometry covariance timing from the previous successful frame to the
current update; every other ROS 1 interface remains frozen.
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
SHA256SUMS_PATH = REPOSITORY / "test/data/sensor_frontend/SHA256SUMS"
PHASE2_START_HEAD = "30bb2fc16b3a0c13863c35e561ddcaaa32b67a84"
REFERENCE_BASELINE_HEAD = "abf3b033657396355f5867a4a0f7e546f84fbc9b"
MANIFEST_RELATIVE_PATH = (
    "test/data/sensor_frontend/ros1_interface_manifest.json")
SHA256SUMS_RELATIVE_PATH = "test/data/sensor_frontend/SHA256SUMS"
FROZEN_RESOURCE_DIRECTORIES = ("config", "launch", "msg", "rviz_cfg")
FROZEN_RESOURCE_FILES = ("package.xml",)
CURRENT_PUBLIC_HEADERS = {
    "core/fast_lio_config.hpp",
    "core/fast_lio_core.hpp",
    "core/fast_lio_export.hpp",
    "core/fast_lio_result.hpp",
    "core/measurement_group.hpp",
    "core/mid360_preprocessor.hpp",
    "core/sensor_data.hpp",
    "core/sensor_frontend.hpp",
}
CURRENT_INSTALL_ENTRIES = {
    ("lib", "SHARED_LIBRARY", "libfast_lio_core.so"),
    ("lib", "STATIC_LIBRARY", "libfast_lio_core_frontend.a"),
    ("lib", "STATIC_LIBRARY", "libfast_lio_core_preprocess.a"),
    ("include/fast_lio", "DIRECTORY", "fast_lio"),
    ("share/fast_lio/msg", "FILE", "Pose6D.msg"),
    ("share/fast_lio/cmake", "FILE", "fast_lio-msg-paths.cmake"),
    ("include", "DIRECTORY", "fast_lio"),
    ("share/common-lisp/ros", "DIRECTORY", "fast_lio"),
    ("lib/python3/dist-packages", "DIRECTORY", "fast_lio"),
    ("lib/pkgconfig", "FILE", "fast_lio.pc"),
    ("share/fast_lio/cmake", "FILE", "fast_lio-msg-extras.cmake"),
    ("share/fast_lio/cmake", "FILE", "fast_lioConfig.cmake"),
    ("share/fast_lio/cmake", "FILE", "fast_lioConfig-version.cmake"),
    ("share/fast_lio", "FILE", "package.xml"),
    ("lib/fast_lio", "EXECUTABLE", "fastlio_mapping"),
    ("share/fast_lio", "DIRECTORY", "config"),
    ("share/fast_lio", "DIRECTORY", "launch"),
    ("share/fast_lio", "DIRECTORY", "rviz_cfg"),
}
PHASE3_PUBLISH_FUNCTIONS = (
    "publish_frame_world",
    "publish_frame_body",
    "set_posestamp",
    "publish_odometry",
    "publish_path",
)
EXIT_PCD_CONDITION = "if (!pcl_wait_save->empty() && pcd_save_en)"


def require(condition: bool, message: str) -> None:
    """Raise one concise contract failure."""
    if not condition:
        raise AssertionError(message)


def load_manifest() -> Dict[str, Any]:
    """Load the byte-frozen canonical manifest."""
    with MANIFEST_PATH.open(encoding="utf-8") as stream:
        manifest = json.load(stream)
    require(type(manifest) is dict, "manifest root must be an object")
    return manifest


def read_git_file(commit: str, relative_path: str) -> bytes:
    """Read one reviewed repository file directly from a Git milestone."""
    return subprocess.run(
        ["git", "show", f"{commit}:{relative_path}"],
        cwd=REPOSITORY,
        check=True,
        capture_output=True,
    ).stdout


def list_git_files(commit: str, directory: str) -> List[str]:
    """List every reviewed file below one repository directory."""
    output = subprocess.run(
        ["git", "ls-tree", "-r", "--name-only", commit, "--", directory],
        cwd=REPOSITORY,
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    return sorted(line for line in output.splitlines() if line)


def list_current_files(directory: str) -> List[str]:
    """List every current regular file below one repository directory."""
    root = REPOSITORY / directory
    require(root.is_dir(), f"missing frozen resource directory: {directory}")
    return sorted(
        path.relative_to(REPOSITORY).as_posix()
        for path in root.rglob("*")
        if path.is_file()
    )


def verify_canonical_identity() -> None:
    """Keep the task-1.5 manifest and its SHA inventory byte-for-byte frozen."""
    require(
        MANIFEST_PATH.read_bytes()
        == read_git_file(REFERENCE_BASELINE_HEAD, MANIFEST_RELATIVE_PATH),
        "canonical ROS1 interface manifest identity differs",
    )
    require(
        SHA256SUMS_PATH.read_bytes()
        == read_git_file(REFERENCE_BASELINE_HEAD, SHA256SUMS_RELATIVE_PATH),
        "sensor-frontend SHA256SUMS identity differs",
    )


def verify_frozen_resources() -> None:
    """Compare frozen resources, allowing only the reviewed license correction."""
    for directory in FROZEN_RESOURCE_DIRECTORIES:
        expected_files = list_git_files(PHASE2_START_HEAD, directory)
        actual_files = list_current_files(directory)
        require(
            actual_files == expected_files,
            f"{directory} resource inventory differs",
        )
        for relative_path in expected_files:
            require(
                (REPOSITORY / relative_path).read_bytes()
                == read_git_file(PHASE2_START_HEAD, relative_path),
                f"frozen resource differs: {relative_path}",
            )
    for relative_path in FROZEN_RESOURCE_FILES:
        path = REPOSITORY / relative_path
        require(path.is_file(), f"missing frozen resource: {relative_path}")
        expected = read_git_file(PHASE2_START_HEAD, relative_path)
        if relative_path == "package.xml":
            expected = expected.replace(
                b"<license>BSD</license>",
                b"<license>GPLv2</license>",
                1,
            )
        require(
            path.read_bytes() == expected,
            f"frozen resource differs: {relative_path}",
        )


def find_matching_delimiter(
    text: str,
    opening_index: int,
    opening: str,
    closing: str,
) -> int:
    """Find one balanced delimiter while ignoring quoted C++ characters."""
    require(
        opening_index < len(text) and text[opening_index] == opening,
        f"expected opening delimiter {opening!r}",
    )
    depth = 0
    quote = ""
    escaped = False
    for index in range(opening_index, len(text)):
        character = text[index]
        if quote:
            if escaped:
                escaped = False
            elif character == "\\":
                escaped = True
            elif character == quote:
                quote = ""
            continue
        if character in ("'", '"'):
            quote = character
            continue
        if character == opening:
            depth += 1
        elif character == closing:
            depth -= 1
            if depth == 0:
                return index
    raise AssertionError(f"unterminated delimiter {opening!r}")


def normalize_cpp(source: str) -> str:
    """Remove formatting differences from one frozen C++ interface fragment."""
    return re.sub(r"\s+", "", source)


def extract_calls(source: str, pattern: str) -> List[str]:
    """Extract every balanced C++ call beginning with one regular expression."""
    calls: List[str] = []
    for match in re.finditer(pattern, source):
        opening_index = source.find("(", match.end())
        require(opening_index >= 0, f"call has no argument list: {pattern}")
        closing_index = find_matching_delimiter(
            source, opening_index, "(", ")")
        calls.append(normalize_cpp(source[match.start():closing_index + 1]))
    return calls


def extract_function(source: str, name: str) -> str:
    """Extract the unique textual definition of one reviewed C++ function."""
    definitions: List[str] = []
    pattern = rf"\b{re.escape(name)}\s*\("
    for match in re.finditer(pattern, source):
        opening_parenthesis = source.rfind(
            "(", match.start(), match.end())
        closing_parenthesis = find_matching_delimiter(
            source, opening_parenthesis, "(", ")")
        opening_brace = closing_parenthesis + 1
        while opening_brace < len(source) and source[opening_brace].isspace():
            opening_brace += 1
        if opening_brace >= len(source) or source[opening_brace] != "{":
            continue
        closing_brace = find_matching_delimiter(
            source, opening_brace, "{", "}")
        definitions.append(source[match.start():closing_brace + 1])
    require(
        len(definitions) == 1,
        f"function definition count differs: {name}",
    )
    return definitions[0]


def extract_region(source: str, start_marker: str, end_marker: str) -> str:
    """Extract one source region delimited by reviewed stable comments."""
    start = source.find(start_marker)
    require(start >= 0, f"missing source marker: {start_marker}")
    end = source.find(end_marker, start + len(start_marker))
    require(end >= 0, f"missing source marker: {end_marker}")
    return source[start:end]


def extract_following_block(source: str, marker: str) -> str:
    """Extract the unique braced branch immediately following one marker."""
    require(source.count(marker) == 1, f"branch marker count differs: {marker}")
    start = source.find(marker)
    opening_brace = source.find("{", start + len(marker))
    require(opening_brace >= 0, f"branch has no body: {marker}")
    closing_brace = find_matching_delimiter(
        source, opening_brace, "{", "}")
    return source[opening_brace:closing_brace + 1]


def extract_condition_with_block(source: str, condition: str) -> str:
    """Extract one reviewed condition together with its complete branch body."""
    require(source.count(condition) == 1,
            f"condition marker count differs: {condition}")
    start = source.find(condition)
    block = extract_following_block(source, condition)
    block_start = source.find(block, start + len(condition))
    require(block_start >= 0, f"condition has no branch body: {condition}")
    return source[start:block_start + len(block)]


def extract_case_region(source: str, marker: str) -> str:
    """Extract the unique switch case from its label through its break."""
    require(source.count(marker) == 1, f"case marker count differs: {marker}")
    start = source.find(marker)
    end = source.find("break;", start + len(marker))
    require(end >= 0, f"case has no break: {marker}")
    next_case = source.find("case ", start + len(marker))
    require(next_case < 0 or end < next_case,
            f"case reaches another label before break: {marker}")
    return source[start:end + len("break;")]


def verify_canonical_decisions(manifest: Dict[str, Any]) -> None:
    """Document the three reviewed translations from the frozen manifest."""
    require(manifest["legacy_source_commit"] == PHASE2_START_HEAD,
            "legacy source commit differs")
    require(len(manifest["parameters"]) == 32
            and len(manifest["topics"]) == 8
            and len(manifest["logs"]) == 10,
            "canonical ROS1 inventory differs")
    imu_files = [
        record for record in manifest["files"]
        if record["path"] == "Log/imu.txt"
    ]
    require(len(imu_files) == 1, "canonical imu.txt record differs")
    imu_file = imu_files[0]
    require(imu_file["legacy"] == {
        "creation": "after_imu_initialization", "content": "empty"},
        "legacy imu.txt behavior differs")
    require(imu_file["phase2"] == {"creation": "never"},
            "D2-9 target differs")
    require(imu_file["compatibility"] == "remove"
            and imu_file["decision"] == "D2-9",
            "D2-9 identity differs")


def require_preserved_calls(
    source: str,
    baseline: str,
    pattern: str,
    count: int,
    label: str,
) -> None:
    """Require one source-wide call inventory to equal its frozen baseline."""
    current = sorted(extract_calls(source, pattern))
    expected = sorted(extract_calls(baseline, pattern))
    require(current == expected and len(current) == count,
            f"{label} call inventory differs")


def verify_node_parameters_topics(production_override: str = "") -> None:
    """Compare the final node, parameters, and topic graph to the canonical."""
    production = production_override or production_source_text()
    baseline = read_git_file(
        PHASE2_START_HEAD, "src/laserMapping.cpp").decode("utf-8")
    contracts = (
        ("parameters", r"(?:\.|->)\s*param\b", 32),
        ("subscriptions", r"(?:\.|->)\s*subscribe\b", 2),
        ("publishers", r"(?:\.|->)\s*advertise\b", 6),
        ("getParam", r"(?:\.|->)\s*getParam\b", 0),
        ("getParamCached", r"(?:\.|->)\s*getParamCached\b", 0),
        ("setParam", r"(?:\.|->)\s*setParam\b", 0),
        ("hasParam", r"(?:\.|->)\s*hasParam\b", 0),
        ("deleteParam", r"(?:\.|->)\s*deleteParam\b", 0),
        ("searchParam", r"(?:\.|->)\s*searchParam\b", 0),
        (
            "ros::param APIs",
            r"\bros\s*::\s*param\s*::\s*[A-Za-z_]\w*\b",
            0,
        ),
        ("node initialization", r"\bros\s*::\s*init\b", 1),
        ("main-loop rate", r"\bros\s*::\s*Rate\b", 1),
        ("spinner", r"\bros\s*::\s*spinOnce\b", 1),
    )
    for label, pattern, count in contracts:
        require_preserved_calls(
            production, baseline, pattern, count, label)


def verify_point_cloud_aliases(common_override: str = "") -> None:
    """Lock the point payload and cloud aliases used by both published clouds."""
    source = common_override or (
        REPOSITORY / "include/common_lib.h").read_text(encoding="utf-8")
    point_type_declarations = re.findall(
        r"^[ \t]*typedef[ \t]+[^;\n]+[ \t]+PointType[ \t]*;[ \t]*$",
        source,
        re.MULTILINE,
    )
    cloud_declarations = re.findall(
        r"^[ \t]*typedef[ \t]+[^;\n]+[ \t]+PointCloudXYZI[ \t]*;[ \t]*$",
        source,
        re.MULTILINE,
    )
    require(
        len(point_type_declarations) == 1
        and normalize_cpp(point_type_declarations[0])
        == "typedefpcl::PointXYZINormalPointType;",
        "PointType alias differs",
    )
    require(
        len(cloud_declarations) == 1
        and normalize_cpp(cloud_declarations[0])
        == "typedefpcl::PointCloud<PointType>PointCloudXYZI;",
        "PointCloudXYZI alias differs",
    )


def identifier_line_inventory(source: str, identifier: str) -> List[str]:
    """Return every normalized source line that names one global interface."""
    pattern = re.compile(rf"\b{re.escape(identifier)}\b")
    return [
        normalize_cpp(line)
        for line in source.splitlines()
        if pattern.search(line)
    ]


def require_ordered_fragments(
    source: str,
    event: str,
    fragments: Sequence[str],
) -> None:
    """Require source fragments to appear exactly once in reviewed order."""
    positions: List[int] = []
    for fragment in fragments:
        require(
            source.count(fragment) == 1,
            f"{event} source evidence count differs: {fragment}",
        )
        positions.append(source.find(fragment))
    require(positions == sorted(positions), f"{event} order differs")


def verify_mapping_adapter_boundary(source: str) -> None:
    """Keep all phase-3 algorithm ownership inside MappingEngine."""
    normalized = normalize_cpp(source)
    require_fragments(
        normalized,
        "phase-3 MappingEngine adapter",
        (
            "std::unique_ptr<fast_lio::core::MappingEngine>mapping_engine;",
            "output_request.undistorted_world="
            "(scan_pub_en&&dense_pub_en)||pcd_save_en;",
            "output_request.undistorted_imu_body="
            "scan_pub_en&&scan_body_pub_en;",
            "mapping_engine->process("
            "measurement,first_lidar_time,output_request)",
            "fast_lio::ros1::coordinateMappingResult(",
        ),
    )
    forbidden_identifiers = (
        "KD_TREE",
        "ikdtree",
        "ImuProcessor",
        "ImuFilter",
        "state_ikfom",
        "h_share_model",
        "lasermap_fov_segment",
        "map_incremental",
        "Nearest_Points",
        "point_selected_surf",
        "laserCloudOri",
        "corr_normvect",
    )
    for identifier in forbidden_identifiers:
        require(
            re.search(rf"\b{re.escape(identifier)}\b", source) is None,
            f"ROS adapter reintroduced mapping ownership: {identifier}",
        )


def verify_node_output_contract(source: str) -> None:
    """Lock phase-3 path, cloud, covariance, TF, and binary PCD semantics."""
    require(
        not re.search(r"\b(?:publish_count|PUBFRAME_PERIOD)\b", source),
        "removed publish counter was reintroduced",
    )
    for function_name in PHASE3_PUBLISH_FUNCTIONS:
        require(
            extract_function(source, function_name),
            f"missing phase-3 output function: {function_name}",
        )

    require_fragments(
        normalize_cpp(source),
        "published message initialization",
        (
            "nav_msgs::Pathpath;",
            "path.header.stamp=ros::Time::now();",
            'path.header.frame_id="camera_init";',
        ),
    )

    odometry_function = normalize_cpp(
        extract_function(source, "publish_odometry"))
    require_fragments(
        odometry_function,
        "current-frame Odometry and TF",
        (
            "fast_lio::ros1::makeOdometryMessage("
            "lidar_end_time,result)",
            "fast_lio::ros1::makeTransformMessage("
            "lidar_end_time,result)",
        ),
    )
    adapter_source = (
        REPOSITORY / "src/ros1/mapping_result_adapter.cpp"
    ).read_text(encoding="utf-8")
    normalized_adapter = normalize_cpp(adapter_source)
    require_fragments(
        normalized_adapter,
        "runtime-tested current-frame Odometry and TF conversion",
        (
            'output.header.frame_id="camera_init";',
            'output.child_frame_id="body";',
            "result.current_odometry_covariance.size()",
            "output.pose.covariance[index]="
            "result.current_odometry_covariance[index];",
            "copyOrientation(state,output.transform.rotation);",
        ),
    )
    quaternion_function = normalize_cpp(
        extract_function(source, "stateQuaternion"))
    require_fragments(
        quaternion_function,
        "exact IKFoM quaternion forwarding",
        (
            "state.orientation_quaternion[3],",
            "state.orientation_quaternion[0],",
            "state.orientation_quaternion[1],",
            "state.orientation_quaternion[2]",
        ),
    )
    require(
        "rotationMatrix(" not in quaternion_function
        and ".normalize(" not in quaternion_function,
        "ROS adapter reconstructs or normalizes the copied IKFoM quaternion",
    )
    euler_function = normalize_cpp(
        extract_function(source, "eulerDegrees"))
    require_fragments(
        euler_function,
        "exact IKFoM Euler source",
        (
            "conststd::array<double,4>&quaternion",
            "constdoublex=quaternion[0];",
            "constdoublew=quaternion[3];",
        ),
    )
    require(
        "rotationMatrix(" not in euler_function
        and "Eigen::Quaternion" not in euler_function,
        "ROS adapter reconstructs a quaternion before legacy Euler conversion",
    )
    require_ordered_fragments(
        odometry_function,
        "D3-11 current covariance publication",
        (
            "pubOdomAftMapped.publish(",
            "broadcaster.sendTransform(",
        ),
    )

    path_function = normalize_cpp(extract_function(source, "publish_path"))
    require_fragments(
        path_function,
        "path publication",
        (
            'msg_body_pose.header.frame_id="camera_init";',
            "if(path_frame_count%10==0)",
            "path.poses.push_back(msg_body_pose);",
            "pubPath.publish(path);",
        ),
    )

    world_function = extract_function(source, "publish_frame_world")
    normalized_world = normalize_cpp(world_function)
    require(
        normalized_world.count("pcdFile(") == 1
        and normalized_world.count(".writeBinary(") == 1,
        "scans_N PCD mapping/write count differs",
    )
    require_fragments(
        normalized_world,
        "world cloud and scans_N binary PCD",
        (
            "dense_pub_en?result.undistorted_world:"
            "result.downsampled_world;",
            "fast_lio::ros1::makePointCloudMessage("
            'lidar_end_time,"camera_init",view)',
            "fast_lio::ros1::appendPointCloudView("
            "result.undistorted_world,*pcl_wait_save);",
            "conststd::stringall_points_dir=runtime_paths.pcdFile("
            '"scans_"+std::to_string(pcd_index)+".pcd");',
            "if(pcd_writer.writeBinary("
            "all_points_dir,*pcl_wait_save)==0)",
        ),
    )

    body_function = normalize_cpp(
        extract_function(source, "publish_frame_body"))
    require_fragments(
        body_function,
        "body cloud publication",
        (
            "fast_lio::ros1::makePointCloudMessage("
            'lidar_end_time,"body",'
            "result.undistorted_imu_body)",
            "pubLaserCloudFullBody.publish(",
        ),
    )

    exit_block = extract_condition_with_block(source, EXIT_PCD_CONDITION)
    normalized_exit = normalize_cpp(exit_block)
    require(
        normalized_exit.count("pcdFile(") == 1
        and normalized_exit.count(".writeBinary(") == 1,
        "exit scans.pcd mapping/write count differs",
    )
    require_fragments(
        normalized_exit,
        "exit binary scans.pcd",
        (
            EXIT_PCD_CONDITION.replace(" ", ""),
            'conststd::stringfile_name="scans.pcd";',
            "conststd::stringall_points_dir="
            "runtime_paths->pcdFile(file_name);",
            "if(pcd_writer.writeBinary("
            "all_points_dir,*pcl_wait_save)==0)",
        ),
    )

    require(
        "cloudFromView" not in source,
        "ROS node retains the removed full-cloud copy",
    )
    require_fragments(
        normalized_adapter,
        "direct synchronous point-view consumption",
        (
            "pcl::toROSMsg(requireCloud(view),output);",
            "target+=requireCloud(view);",
        ),
    )


def verify_phase3_output_order(source: str) -> None:
    """Lock the selected D3-5/D3-9 successful and fault output order."""
    main_function = normalize_cpp(extract_function(source, "main"))
    require_ordered_fragments(
        main_function,
        "mapping coordination",
        (
            "mapping_engine->process(",
            "fast_lio::ros1::coordinateMappingResult(",
        ),
    )
    fault_block = normalize_cpp(extract_following_block(
        main_function,
        "process_action=="
        "fast_lio::ros1::ProcessAction::kFaultLatched"))
    require_ordered_fragments(
        fault_block,
        "D3-5 late-fault handling",
        (
            "publish_measurement_diagnostics(process_result);",
            'ROS_FATAL("Mappingenginefaultlatched;restartrequired");',
            "runtime_fault_latched=true;",
            "break;",
        ),
    )
    require(
        "publish_odometry(" not in fault_block
        and "writeStateLog(" not in fault_block
        and "publish_frame_" not in fault_block,
        "mapping fault branch emits successful-frame output",
    )

    success_start = main_function.find(
        "constdoublerelative_time_seconds=")
    require(success_start >= 0, "missing successful mapping output region")
    success_region = main_function[success_start:]
    require(
        "process_result.logical_stages[stage_index]" in success_region,
        "ROS node does not consume the core logical-stage sequence",
    )
    require_ordered_fragments(
        success_region,
        "D3-9 successful-frame logical output",
        (
            "writeStateLog(fout_pre,",
            "publish_measurement_diagnostics(process_result);",
            "publish_odometry(",
            "publish_path(",
            "publish_frame_world(",
            "publish_frame_body(",
        ),
    )


def verify_published_data_and_tf(
    manifest: Dict[str, Any],
    production_override: str = "",
) -> None:
    """Keep publication fields, activation, and the single dynamic TF stable."""
    source = (REPOSITORY / "src/laserMapping.cpp").read_text(
        encoding="utf-8")
    production = production_override or production_source_text()
    verify_mapping_adapter_boundary(source)
    verify_node_output_contract(source)
    verify_phase3_output_order(source)
    require(len(extract_calls(
        production, r"\.\s*sendTransform\b")) == 1,
            "dynamic transform count differs")
    require(
        "StaticTransformBroadcaster" not in production
        and "static_transform_publisher" not in production,
        "a static transform interface was added",
    )
    require(
        "advertiseService" not in production
        and "serviceClient" not in production
        and "actionlib" not in production,
        "a service or action interface was added",
    )
    require(len(manifest["published_data"]) == 4,
            "published-data manifest count differs")
    require(len(manifest["dynamic_transforms"]) == 1,
            "dynamic-transform manifest count differs")
    require(not manifest["static_transforms"],
            "static-transform manifest must remain empty")
    require(not manifest["services"] and not manifest["actions"],
            "service/action manifest must remain empty")


def require_fragments(
    source: str,
    event: str,
    fragments: Sequence[str],
) -> None:
    """Require every source fragment that proves one selected interface event."""
    for fragment in fragments:
        require(fragment in source,
                f"{event} source evidence differs: {fragment}")


def verify_selected_logs(
    manifest: Dict[str, Any],
    node_override: str = "",
) -> None:
    """Verify the ten selected log levels and their final trigger evidence."""
    expected_events = {
        "livox_point_count_mismatch",
        "lidar_timestamp_rollback",
        "corrected_imu_timestamp_rollback",
        "lidar_imu_difference_over_10_seconds_without_self_sync",
        "self_sync_established",
        "unsupported_lidar_or_invalid_preprocess_config",
        "output_directory_or_required_log_open_failure",
        "resolved_output_directory",
        "imu_initialization_complete",
        "pcd_write_failure",
    }
    records = {record["event"]: record for record in manifest["logs"]}
    require(set(records) == expected_events,
            "selected log event inventory differs")

    node = node_override or (
        REPOSITORY / "src/laserMapping.cpp").read_text(encoding="utf-8")
    adapter = (
        REPOSITORY / "src/ros1/mid360_message_adapter.cpp").read_text(
            encoding="utf-8")
    frontend_runtime = (
        REPOSITORY / "src/core/sensor_frontend_runtime.cpp").read_text(
            encoding="utf-8")
    runtime_paths = (REPOSITORY / "src/ros1/runtime_paths.cpp").read_text(
        encoding="utf-8")
    lidar_logs = extract_function(node, "log_lidar_push_result")
    imu_logs = extract_function(node, "log_imu_push_result")

    require_fragments(
        adapter,
        "livox_point_count_mismatch",
        ("message.point_num != message.points.size()", "ROS_ERROR_STREAM("),
    )
    lidar_rollback_branch = extract_following_block(
        lidar_logs, "ResetReason::kLidarRawTimeRollback")
    require_fragments(
        lidar_rollback_branch,
        "lidar_timestamp_rollback",
        ('ROS_ERROR("lidar loop back, start new frontend epoch")',),
    )
    # D2-4 intentionally detects rollback in the raw IMU clock domain. This is
    # the reviewed final evidence for the canonical corrected-time warning.
    imu_rollback_case = extract_case_region(
        imu_logs, "case fast_lio::core::ResetReason::kImuRawTimeRollback:")
    require_fragments(
        imu_rollback_case,
        "corrected_imu_timestamp_rollback",
        ('ROS_WARN("imu loop back, start new frontend epoch")',),
    )

    require_fragments(
        frontend_runtime,
        "lidar_imu_difference_over_10_seconds_without_self_sync",
        (
            "kUnsynchronizedWarningThresholdSeconds = 10.0",
            "sensorTimeDifferenceWarning(",
            "config_.self_sync_enabled",
            "latest_corrected_imu_time_seconds_",
            "imu_queue_.empty()",
        ),
    )
    unsynchronized_warning_branch = extract_following_block(
        lidar_logs, "result.sensor_time_difference_warning.has_value()")
    require_fragments(
        unsynchronized_warning_branch,
        "lidar_imu_difference_over_10_seconds_without_self_sync",
        (
            "printf(",
            '"IMU and LiDAR not Synced, IMU time: %lf, "',
            '"lidar header time: %lf \\n"',
        ),
    )

    # D2-4 retains the canonical latest-corrected-IMU self-sync comparison.
    require_fragments(
        frontend_runtime,
        "self_sync_established",
        (
            "shouldEstablishSelfSync(",
            "latest_corrected_imu_time_seconds_",
            "> 1.0",
        ),
    )
    self_sync_branch = extract_following_block(
        lidar_logs, "ResetReason::kSelfSyncEstablished")
    require_fragments(
        self_sync_branch,
        "self_sync_established",
        (
            "printf(",
            '"Self sync IMU and LiDAR established a new frontend epoch\\n"',
        ),
    )

    require_fragments(
        node,
        "unsupported_lidar_or_invalid_preprocess_config",
        (
            "lidar_type != 1",
            "Unsupported preprocess/lidar_type",
            "Invalid Mid-360 preprocessing configuration",
            "ROS_FATAL(",
        ),
    )
    require_fragments(
        runtime_paths,
        "output_directory_or_required_log_open_failure",
        ("Cannot create FAST-LIO output directory", "std::runtime_error"),
    )
    require_fragments(
        node,
        "output_directory_or_required_log_open_failure",
        (
            "Cannot open runtime position log",
            "Cannot open debug logs",
            "ROS_FATAL(",
        ),
    )
    require_fragments(
        node,
        "resolved_output_directory",
        ("FAST-LIO output directory: %s", "ROS_INFO("),
    )
    initialization_completed_branch = extract_following_block(
        node, "process_result.initialization_completed")
    require_fragments(
        initialization_completed_branch,
        "imu_initialization_complete",
        ('ROS_INFO("IMU Initial Done")',),
    )
    require_fragments(
        node,
        "pcd_write_failure",
        ("writeBinary(", "Failed to save PCD to %s", "ROS_ERROR("),
    )


def production_source_files() -> List[Path]:
    """List current production C/C++ sources without tests or documentation."""
    extensions = {".c", ".cc", ".cpp", ".cxx", ".h", ".hpp"}
    files: List[Path] = []
    for directory in ("src", "include"):
        files.extend(
            path
            for path in (REPOSITORY / directory).rglob("*")
            if path.is_file() and path.suffix in extensions
        )
    return sorted(files)


def production_source_text() -> str:
    """Join production C/C++ sources for repository-wide ROS interface scans."""
    return "\n".join(
        path.read_text(encoding="utf-8", errors="replace")
        for path in production_source_files()
    )


def verify_runtime_timing_contract(source: str, baseline: str) -> None:
    """Lock the timing CSV and its ready-group preprocessing measurement."""
    current_csv_calls = [
        call
        for call in extract_calls(source, r"\bfprintf\b")
        if call.startswith("fprintf(fp2,")
    ]
    baseline_csv_calls = [
        call
        for call in extract_calls(baseline, r"\bfprintf\b")
        if call.startswith("fprintf(fp2,")
    ]
    def format_literal(call: str) -> str:
        """Extract the first C string passed after fp2."""
        matched = re.match(
            r'fprintf\(fp2,\s*("(?:\\.|[^"])*")',
            call,
            flags=re.DOTALL,
        )
        require(matched is not None, "cannot parse runtime CSV format")
        return matched.group(1)

    require(
        len(current_csv_calls) == 2
        and len(baseline_csv_calls) == 2
        and [format_literal(call) for call in current_csv_calls]
        == [format_literal(call) for call in baseline_csv_calls],
        "runtime timing CSV header or row format differs",
    )

    ready_group_region = normalize_cpp(extract_region(
        source,
        "if (measurement_action !=",
        "status = ros::ok();",
    ))
    ordered_steps = (
        "fast_lio::core::MeasurementGroup&measurement="
        "*measurement_result.measurement;",
        "constdoublecurrent_preprocessing_duration_seconds="
        "measurement_result.preprocessing_duration_seconds.value_or(0.0);",
        "timing_records.push_back({",
        "current_preprocessing_duration_seconds});",
    )
    positions: List[int] = []
    for step in ordered_steps:
        require(
            ready_group_region.count(step) == 1,
            f"runtime timing ready-group step differs: {step}",
        )
        positions.append(ready_group_region.find(step))
    require(
        positions == sorted(positions),
        "runtime timing ready-group step order differs",
    )
    require(
        "MAXN" not in source
        and "time_log_counter" not in source
        and not re.search(r"\bs_plot\d*\b", source)
        and "timing_records.reserve(kLegacyTimingInitialCapacity);" in source
        and "for (const TimingRecord& record : timing_records)" in source,
        "runtime timing history still has a fixed write bound",
    )
    normalized = normalize_cpp(source)
    require_fragments(
        normalized,
        "legacy timing field semantics",
        (
            "timings.matching_seconds/frame_num;",
            "timings.pre_map_commit_seconds/frame_num;",
            "(timings.jacobian_construction_seconds+"
            "timings.filter_solve_seconds)/frame_num;",
            "timings.jacobian_construction_seconds/frame_num;",
            "timings.map_incremental_seconds,0.0,",
        ),
    )
    require(
        normalized.count("timings.pre_map_commit_seconds") == 2,
        "ave ICP does not consistently use the legacy pre-map interval",
    )


def verify_runtime_files(manifest: Dict[str, Any]) -> None:
    """Verify preserved output paths and the sole D2-9 file removal."""
    runtime_path = "src/ros1/runtime_paths.cpp"
    runtime_source = (REPOSITORY / runtime_path).read_bytes()
    require(
        runtime_source == read_git_file(PHASE2_START_HEAD, runtime_path),
        "runtime output-directory implementation differs",
    )

    node = (REPOSITORY / "src/laserMapping.cpp").read_text(encoding="utf-8")
    baseline_node = read_git_file(
        PHASE2_START_HEAD, "src/laserMapping.cpp").decode("utf-8")
    verify_runtime_timing_contract(node, baseline_node)
    actual_log_files = set(re.findall(
        r'(?:->|\.)logFile\(\s*"([^"]+)"', node))
    expected_log_files = {
        "mat_pre.txt",
        "mat_out.txt",
        "dbg.txt",
        "pos_log.txt",
        "fast_lio_time_log.csv",
    }
    require(actual_log_files == expected_log_files,
            "runtime log file inventory differs")

    imu_references = [
        path.relative_to(REPOSITORY).as_posix()
        for path in production_source_files()
        if "imu.txt" in path.read_text(encoding="utf-8", errors="replace")
    ]
    require(not imu_references,
            f"D2-9 imu.txt remains in production: {imu_references}")
    phase2_files = {
        record["path"]
        for record in manifest["files"]
        if record["path"] != "Log/imu.txt"
    }
    require(len(phase2_files) == 9, "phase-2 runtime file count differs")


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


def extract_install_entries(
    install_plan: str,
) -> List[Tuple[str, str, str]]:
    """Flatten Catkin file-install blocks into destination/type/source names."""
    pattern = re.compile(
        r'file\(INSTALL DESTINATION "\$\{CMAKE_INSTALL_PREFIX\}/'
        r'(?P<destination>[^"]+)" TYPE (?P<type>[A-Z_]+) '
        r'FILES(?P<files>.*?)\)',
        re.DOTALL,
    )
    matches = list(pattern.finditer(install_plan))
    require(
        len(matches)
        == install_plan.count('file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/'),
        "unparsed Catkin install block",
    )
    entries: List[Tuple[str, str, str]] = []
    for match in matches:
        for source in re.findall(r'"([^"]+)"', match.group("files")):
            source_name = Path(source.rstrip("/")).name
            entries.append(
                (match.group("destination"), match.group("type"), source_name))
    return entries


def verify_install_inventory(install_plan: str) -> None:
    """Reject every install entry outside the reviewed final inventory."""
    entries = extract_install_entries(install_plan)
    require(
        len(entries) == len(CURRENT_INSTALL_ENTRIES)
        and set(entries) == CURRENT_INSTALL_ENTRIES,
        f"install entry inventory differs: {sorted(entries)}",
    )


def verify_exported_libraries(config: str) -> None:
    """Allow only the two reviewed package-owned exported libraries."""
    library_sets = re.findall(
        r'^set\(libraries "([^"]*)"\)$', config, re.MULTILINE)
    require(len(library_sets) == 1,
            "catkin exported library declaration differs")
    package_targets = [
        library
        for library in library_sets[0].split(";")
        if library and not library.startswith("-l")
    ]
    require(
        package_targets
        == [
            "fast_lio_core",
            "fast_lio_core_frontend",
            "fast_lio_core_preprocess",
        ],
        "catkin exported core target inventory differs",
    )


def verify_public_frontend_dependency_boundary() -> None:
    """Keep the installed frontend and its test twin independent of OpenMP."""
    cmake = (REPOSITORY / "CMakeLists.txt").read_text(encoding="utf-8")
    frontend_links = extract_region(
        cmake,
        "target_link_libraries(fast_lio_core_frontend",
        "set_target_properties(fast_lio_core_frontend",
    )
    testable_links = extract_region(
        cmake,
        "target_link_libraries(fast_lio_core_frontend_testable",
        "fast_lio_enable_sanitizers(fast_lio_core_frontend_testable",
    )
    package_config = (
        REPOSITORY / "cmake/fast_lioConfig.cmake.in"
    ).read_text(encoding="utf-8")
    require(
        "OpenMP::OpenMP_CXX" not in frontend_links,
        "public core_frontend links OpenMP",
    )
    require(
        "OpenMP::OpenMP_CXX" not in testable_links,
        "testable core_frontend links unused OpenMP",
    )
    require(
        "find_dependency(OpenMP" not in package_config,
        "installed package still requires OpenMP",
    )


def verify_install_plan(build_directory: Path) -> None:
    """Verify exact public install/export mappings and reject internal targets."""
    plan_path = build_directory / "cmake_install.cmake"
    require(plan_path.is_file(), f"missing install plan: {plan_path}")
    plan = plan_path.read_text(encoding="utf-8")
    verify_install_inventory(plan)
    headers = {
        path.relative_to(REPOSITORY / "include/fast_lio").as_posix()
        for path in (REPOSITORY / "include/fast_lio").rglob("*")
        if path.is_file()
    }
    require(headers == CURRENT_PUBLIC_HEADERS,
            f"public core header inventory differs: {sorted(headers)}")

    forbidden_install_tokens = (
        "libfast_lio_core_imu.a",
        "fast_lio_ros1_",
        "fast_lio_core_frontend_testable",
        "fast_lio_core_mapping_testable",
        "imu_processor.hpp",
        "_test_access.hpp",
    )
    for token in forbidden_install_tokens:
        require(token not in plan, f"internal install surface exposed: {token}")

    config_path = (
        build_directory
        / "catkin_generated/installspace/fast_lioConfig.cmake")
    require(config_path.is_file(), f"missing generated config: {config_path}")
    config = config_path.read_text(encoding="utf-8")
    verify_exported_libraries(config)
    require("fast_lio_ros1_" not in config,
            "catkin config exports an internal ROS target")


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
        verify_canonical_identity()
        verify_canonical_decisions(manifest)
        verify_frozen_resources()
        verify_node_parameters_topics()
        verify_point_cloud_aliases()
        verify_published_data_and_tf(manifest)
        verify_selected_logs(manifest)
        verify_runtime_files(manifest)
        verify_pose6d(manifest)
        verify_public_frontend_dependency_boundary()
        verify_install_plan(arguments.build_directory.resolve())
    except (
        AssertionError, KeyError, OSError, subprocess.CalledProcessError,
        SyntaxError, TypeError, ValueError,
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
