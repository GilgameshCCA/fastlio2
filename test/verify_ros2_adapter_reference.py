#!/usr/bin/env python3
"""Verify the frozen Phase 5 migration evidence and ROS 2 production presence.

Reference-only mode reads the ROS 1 migration sources from the frozen Phase 5
Git commit. Default mode additionally requires every current ROS 2 production
surface. Expected-missing mode remains an unregistered checkpoint harness.
"""

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path


REPOSITORY = Path(__file__).resolve().parents[1]
REFERENCE_DIRECTORY = REPOSITORY / "test/data/ros2_adapter"
SHA256SUMS = REFERENCE_DIRECTORY / "SHA256SUMS"
FROZEN_SOURCE_COMMIT = "c473567526391f4e67fc33dad5c642d36da715dc"
TASK_DOCUMENT_PATHS = (
    REPOSITORY / "重构文档/重构执行文档/五期重构任务.md",
    REPOSITORY / "重构文档/重构执行文档/归档/五期重构任务.md",
)
REFERENCE_FILES = {
    "test/data/ros2_adapter/logging_manifest.json",
    "test/data/ros2_adapter/ros1_migration_inventory.json",
    "test/data/ros2_adapter/ros2_interface_expected.json",
    "test/data/ros2_adapter/runtime_contract_expected.json",
    "test/ros2_adapter_core_session_time_contract_test.cpp",
    "test/verify_core_session_time_contract.py",
    "test/verify_ros2_adapter_reference.py",
}
IMPLEMENTATION_EVOLVED_CORE_SOURCES = {
    "include/fast_lio/core/fast_lio_result.hpp": (
        "f75a15118adb34b8bf4e6beceee8ccf7447b635e395a30965dd3aa065e4b083a",
        b"  // Begin time relative to this session's first ready LiDAR-group anchor.\n"
        b"  double session_relative_lidar_begin_time_seconds = 0.0;\n",
    ),
    "src/core/mapping_engine.cpp": (
        "573850675f798504d2aa42d537e944e62cc0b9e8f8d4fe05a197c495f00cee3c",
        b"  result.session_relative_lidar_begin_time_seconds =\n"
        b"      measurement.lidar_begin_time_seconds -\n"
        b"      first_lidar_time_seconds;\n",
    ),
    "src/core/mapping_engine.hpp": (
        "c41df8c33d17db1a3679f3d1adb7a3c503cf950ac97a1b03c79a46b29f64248b",
        b"  // Current begin time minus this session's first ready-group anchor.\n"
        b"  double session_relative_lidar_begin_time_seconds = 0.0;\n",
    ),
    "src/core/result_pool_materialization.cpp": (
        "44a007d13d5afe8a8e725e6a8422cb830e35ccb9ea65371d517f62d7eeedefeb",
        b"  target.result.session_relative_lidar_begin_time_seconds =\n"
        b"      mapping_result.session_relative_lidar_begin_time_seconds;\n",
    ),
}
PRODUCTION_FILES = (
    "ros2/fast_lio_ros2/package.xml",
    "ros2/fast_lio_ros2/CMakeLists.txt",
    "ros2/fast_lio_ros2/src/mid360_message_adapter.hpp",
    "ros2/fast_lio_ros2/src/mid360_message_adapter.cpp",
    "ros2/fast_lio_ros2/src/imu_message_adapter.hpp",
    "ros2/fast_lio_ros2/src/imu_message_adapter.cpp",
    "ros2/fast_lio_ros2/src/output_channel.hpp",
    "ros2/fast_lio_ros2/src/output_channel.cpp",
    "ros2/fast_lio_ros2/src/result_adapter.hpp",
    "ros2/fast_lio_ros2/src/result_adapter.cpp",
    "ros2/fast_lio_ros2/src/runtime_output.hpp",
    "ros2/fast_lio_ros2/src/runtime_output.cpp",
    "ros2/fast_lio_ros2/src/fast_lio_node.hpp",
    "ros2/fast_lio_ros2/src/fast_lio_node.cpp",
    "ros2/fast_lio_ros2/src/main.cpp",
    "ros2/fast_lio_ros2/config/mid360.yaml",
    "ros2/fast_lio_ros2/launch/mapping_mid360.launch.py",
    "ros2/fast_lio_ros2/launch/gdb_debug_example.launch.py",
    "ros2/fast_lio_ros2/rviz/loam_livox.rviz",
)


def require(condition, message):
    """Raise one concise reference-contract failure."""
    if not condition:
        raise AssertionError(message)


def unique_json_object(pairs):
    """Build one JSON object while rejecting duplicate keys."""
    value = {}
    for key, item in pairs:
        require(key not in value, "duplicate JSON key: {}".format(key))
        value[key] = item
    return value


def load_json(name):
    """Load one reference JSON object by basename."""
    path = REFERENCE_DIRECTORY / name
    with path.open(encoding="utf-8") as stream:
        value = json.load(stream, object_pairs_hook=unique_json_object)
    require(type(value) is dict, "{} root must be an object".format(name))
    return value


def file_sha256(path):
    """Return the lowercase SHA-256 of one repository file."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def frozen_source(relative):
    """Read one Phase 5 migration source blob from the frozen Git commit."""
    result = subprocess.run(
        ["git", "-C", str(REPOSITORY), "show",
         "{}:{}".format(FROZEN_SOURCE_COMMIT, relative)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False)
    require(result.returncode == 0,
            "missing frozen source: {}".format(relative))
    return result.stdout


def frozen_json(relative):
    """Parse one frozen JSON source while rejecting duplicate object keys."""
    return json.loads(
        frozen_source(relative).decode("utf-8"),
        object_pairs_hook=unique_json_object)


def load_task_document():
    """Load the unique Phase 5 task document before or after archiving."""
    existing = [path for path in TASK_DOCUMENT_PATHS if path.is_file()]
    require(len(existing) == 1,
            "Phase 5 task document must exist at exactly one valid path")
    return existing[0].read_text(encoding="utf-8")


def verify_evolved_source(relative, payload):
    """Require one exact authorized insertion over its frozen baseline."""
    expected, insertion = IMPLEMENTATION_EVOLVED_CORE_SOURCES[relative]
    require(payload.count(insertion) == 1,
            "authorized core insertion differs: {}".format(relative))
    baseline = payload.replace(insertion, b"", 1)
    require(hashlib.sha256(baseline).hexdigest() == expected,
            "core source differs outside authorized insertion: {}".format(relative))


def verify_sha256sums():
    """Verify the self-excluding, repository-relative SHA inventory."""
    require(SHA256SUMS.is_file(), "missing ros2_adapter/SHA256SUMS")
    entries = {}
    for line in SHA256SUMS.read_text(encoding="utf-8").splitlines():
        digest, relative = line.split("  ", 1)
        require(relative not in entries, "duplicate SHA path: {}".format(relative))
        entries[relative] = digest
    require(set(entries) == REFERENCE_FILES,
            "reference SHA path set differs: {}".format(sorted(entries)))
    require("test/data/ros2_adapter/SHA256SUMS" not in entries,
            "SHA256SUMS must not contain itself")
    require(list(entries) == sorted(entries), "SHA256SUMS paths must be sorted")
    for relative, expected in entries.items():
        path = REPOSITORY / relative
        require(path.is_file(), "missing SHA target: {}".format(relative))
        require(file_sha256(path) == expected,
                "SHA mismatch: {}".format(relative))


def verify_source_inventory(inventory, canonical):
    """Verify frozen source provenance and unchanged ROS 1 surfaces."""
    require(inventory["source_policy"]["frozen_git_commit"] ==
            FROZEN_SOURCE_COMMIT,
            "frozen migration source commit differs")
    surface = inventory["observable_surface"]
    canonical_names = [entry["name"] for entry in canonical["parameters"]]
    require(surface["parameter_count"] == 32, "ROS 1 parameter count must be 32")
    require(surface["parameter_names"] == canonical_names,
            "ROS 1 parameter order differs from canonical manifest")
    topics = surface["topics"]
    canonical_topics = canonical["topics"]
    require(len(topics) == len(canonical_topics) == 8,
            "ROS 1 topic count must be 8")
    require([(entry["direction"], entry["name"]) for entry in topics] == [
        (entry["direction"], entry["default_name"])
        for entry in canonical_topics
    ], "ROS 1 topic mapping differs from canonical manifest")
    require(inventory["result_recoverability"]["overall"].startswith(
        "one minimal read-only timing gap"),
        "gap analysis must retain the one session-time field gap")
    inventory_paths = {source["path"] for source in inventory["sources"]}
    for source in inventory["sources"]:
        payload = frozen_source(source["path"])
        if source["path"] in IMPLEMENTATION_EVOLVED_CORE_SOURCES:
            require(IMPLEMENTATION_EVOLVED_CORE_SOURCES[source["path"]][0] ==
                    source["sha256"],
                    "authorized baseline differs from inventory: {}".format(
                        source["path"]))
            verify_evolved_source(source["path"], payload)
            continue
        require(hashlib.sha256(payload).hexdigest() == source["sha256"],
                "inventory source SHA mismatch: {}".format(source["path"]))
    for relative in IMPLEMENTATION_EVOLVED_CORE_SOURCES:
        if relative not in inventory_paths:
            verify_evolved_source(relative, frozen_source(relative))


def verify_parameter_mapping(interface, canonical):
    """Verify all 32 identity names and ROS-native type differences."""
    contract = interface["parameter_contract"]
    parameters = contract["parameters"]
    canonical_by_name = {entry["name"]: entry for entry in canonical["parameters"]}
    require(contract["mapping"] == "identity", "parameter mapping must be identity")
    require(contract["count"] == len(parameters) == 32,
            "ROS 2 parameter count must be 32")
    require([entry["name"] for entry in parameters] == list(canonical_by_name),
            "ROS 2 parameter names/order must match ROS 1")
    for entry in parameters:
        source = canonical_by_name[entry["name"]]
        require(entry["ros1_type"] == source["type"],
                "ROS 1 type mismatch for {}".format(entry["name"]))
    interval = parameters[29]
    require(interval["name"] == "pcd_save/interval", "interval index changed")
    require(interval["code_default"] == interval["launch_value"] == 50,
            "ROS 2 PCD interval default must be 50")
    require(interval["valid_range_inclusive"] == [1, 100],
            "ROS 2 PCD interval range must be [1,100]")
    require(parameters[15]["name"] == "mapping/det_range" and
            parameters[15]["ros2_type"] == "DOUBLE" and
            parameters[15]["target_type"] == "float",
            "det_range DOUBLE-to-float mapping differs")
    integer_names = {
        entry["name"] for entry in parameters if entry["ros1_type"] == "int"
    }
    require(integer_names == {
        "max_iteration", "preprocess/lidar_type", "preprocess/scan_line",
        "point_filter_num", "pcd_save/interval",
    }, "ROS int parameter set differs")
    adapters = interface["input_adapter_contract"]
    require(adapters["lidar"]["outcomes"] == [
        "accepted", "point_count_mismatch", "non_finite_timestamp",
        "non_finite_point_coordinate",
    ], "LiDAR adapter outcomes differ")
    require(adapters["imu"]["outcomes"] == [
        "accepted", "non_finite_timestamp", "non_finite_specific_force",
        "non_finite_angular_velocity",
    ], "IMU adapter outcomes differ")


def verify_graph(interface):
    """Verify exact topic names, types, bounded QoS, frames, and DDS evidence."""
    graph = interface["graph"]
    topics = graph["topics"]
    require(len(topics) == 8, "ROS 2 topic count must be 8")
    require(graph["application_publisher_count"] == 6,
            "application publisher count must be 6")
    expected_qos = {
        "/livox/lidar": ("RELIABLE", 4),
        "/livox/imu": ("RELIABLE", 256),
        "/cloud_registered": ("BEST_EFFORT", 1),
        "/cloud_registered_body": ("BEST_EFFORT", 1),
        "/cloud_effected": ("BEST_EFFORT", 1),
        "/Laser_map": ("BEST_EFFORT", 1),
        "/Odometry": ("RELIABLE", 10),
        "/path": ("RELIABLE", 1),
    }
    require({entry["name"]: (entry["reliability"], entry["depth"])
             for entry in topics} == expected_qos,
            "topic QoS mapping differs")
    advertise_only = {entry["name"] for entry in topics
                      if entry["state"] == "advertised_only_no_data"}
    require(advertise_only == {"/cloud_effected", "/Laser_map"},
            "advertise-only topic set differs")
    transform = graph["dynamic_tf"]
    require((transform["parent"], transform["child"],
             transform["reliability"], transform["depth"]) ==
            ("camera_init", "body", "RELIABLE", 10),
            "dynamic TF contract differs")
    for evidence in interface["dds_loss_evidence"]:
        require(evidence["status"] == "unknown" and
                evidence["subscription_event_callback"] == "unwired" and
                evidence["numeric_value"] is None and
                evidence["end_to_end_delivery_gap_source"] ==
                "acceptance_tool",
                "DDS loss must remain unknown and unwired")
    dds = interface["dds_loss_contract"]
    require((dds["rclcpp_version"], dds["event_type"]) ==
            ("16.0.19", "rclcpp::QOSMessageLostInfo"),
            "DDS event source contract differs")
    require([(entry["published"], entry["received"],
              entry["delivery_gap"], entry["message_lost_events"])
             for entry in dds["forced_gap_evidence"]] == [
                 (5000, 80, 4920, 0),
                 (50000, 280, 49720, 0),
                 (5000, 11, 4989, 0),
                 (50000, 314, 49686, 0),
             ], "forced DDS gap evidence differs")
    values = interface["value_contract"]
    require((values["path_pose_period"], values["path_max_poses"],
             values["path_pose_frame"], values["path_pose_stamp"],
             values["path_header_frame"], values["path_header_stamp"]) ==
            (10, 1000, "camera_init", "lidar_end_time",
             "camera_init", "node_start_time"),
            "Path value contract differs")
    addition = values["core_read_only_addition_required"]
    require((addition["field"], addition["type"], addition["unit"]) ==
            ("FrameResult::session_relative_lidar_begin_time_seconds",
             "double", "seconds"),
            "minimal core read-only addition differs")
    runtime_files = interface["runtime_files"]
    require(runtime_files["output_root_resolution"] == {
        "configured_nonempty":
            "resolve the configured directory to an absolute root",
        "empty_with_ROS_HOME": "$ROS_HOME/fast_lio",
        "empty_without_ROS_HOME":
            "<current_working_directory>/fast_lio",
    }, "output-root resolution differs")
    require({entry["path"] for entry in runtime_files["files"]} == {
        "Log/mat_pre.txt", "Log/mat_out.txt", "Log/pos_log.txt",
        "Log/fast_lio_time_log.csv", "Log/dbg.txt",
    }, "runtime file set differs")
    rows = runtime_files["row_contracts"]
    require(rows["common_relative_time"] ==
            "FrameResult.session_relative_lidar_begin_time_seconds" and
            len(rows["timing_csv"]["columns"]) == 11,
            "runtime row value contract differs")
    require(runtime_files["removed_legacy_file"] == "Log/imu.txt",
            "removed legacy file differs")
    pcd = runtime_files["pcd"]
    require((pcd["maximum_frames_per_segment"],
             pcd["maximum_points_per_segment"],
             pcd["segment_index_scope"].startswith("restart at 1")) ==
            (100, 1000000, True), "PCD boundary contract differs")
    resources = interface["resources"]
    require((resources["config"], resources["rviz"],
             resources["rviz_fixed_frame"]) ==
            ("config/mid360.yaml", "rviz/loam_livox.rviz", "camera_init"),
            "resource mapping differs")
    require({entry["topic"] for entry in resources["rviz_topic_states"]
             if not entry["enabled"]} == {"/cloud_effected", "/Laser_map"},
            "RViz advertise-only displays must remain disabled")
    dependencies = interface["package_dependencies"]
    require(dependencies["cmake_config"] == ["fast_lio", "PCL"] and
            "catkin" in dependencies["forbidden"] and
            "rosidl_default_generators" in dependencies["forbidden"],
            "independent package dependency boundary differs")
    task_document = load_task_document()
    decisions = {decision for difference in interface["allowed_differences"]
                 for decision in difference["decisions"]}
    for decision in decisions:
        require("| {} |".format(decision) in task_document,
                "allowed difference lacks decision row: {}".format(decision))
    require("D5-31" in decisions, "Pose6D omission must trace to D5-31")


def verify_runtime(runtime):
    """Verify capacities, sink masks, deterministic faults, and shutdown choices."""
    capacities = runtime["capacities"]
    require(capacities == {
        "caller_result_queue": 4,
        "caller_result_queue_handle_bytes": 96,
        "core_result_slots": 6,
        "control_event_fifo": 8,
        "core_pending_event_burst": 2,
        "producer_fault_slots": 1,
        "pending_diagnostic_reason_slots": 1,
        "path_poses": 1000,
        "pcd_segment_frames": 100,
        "pcd_segment_points": 1000000,
        "shutdown_application_work_units": 15,
    }, "runtime capacity table differs")
    require(sum(runtime["shutdown_work_unit_breakdown"].values()) == 15,
            "shutdown work-unit breakdown must sum to 15")
    effects = runtime["result_side_effects"]
    sinks = effects["ordered_sinks"]
    require(effects["mask_width"] == len(sinks) == 11,
            "result sink mask width must be 11")
    require([entry["bit"] for entry in sinks] == list(range(11)),
            "result sink bits must be contiguous")
    require(sinks[10] == {"bit": 10, "name": "frame_log", "gate": "always"},
            "per-frame operational log must not depend on file-log enablement")
    cases = {entry["name"]: entry for entry in runtime["deterministic_cases"]}
    require(cases["result_queue_drop_oldest"]["retained_sequences"] == [2, 3, 4, 5],
            "Q=4 drop-oldest case differs")
    pcd_fault = cases["result_pcd_consumer_fault"]
    require((pcd_fault["completed_mask"], pcd_fault["failed_mask"],
             pcd_fault["skipped_after_fault_mask"]) == (31, 32, 1984),
            "PCD consumer-fault masks differ")
    require(cases["first_diagnostic_sink_fault"][
        "last_completed_delivery_sequence"] is None,
        "first unordered fault watermark must be null")
    diagnostics = runtime["input_diagnostics"]
    require(len(diagnostics["counter_groups"]) == 4 and
            len(diagnostics["pending_reason_set"]) == 8,
            "InputDiagnostics closed sets differ")
    require(runtime["shutdown"]["latch_memory_order"] ==
            "release store by node and acquire load by output thread",
            "shutdown latch ordering differs")


def verify_logging(logging):
    """Verify stable reasons, ownership, levels, throttles, and reset fields."""
    contract = logging["contract"]
    require(contract["reason_token_frozen"] is True and
            contract["message_text_frozen"] is False,
            "logging must freeze reasons but not natural-language text")
    require("without recursively invoking" in contract["log_sink_failure_rule"],
            "log-sink failure must forbid recursive logging")
    events = logging["events"]
    reasons = [entry["reason"] for entry in events]
    require(len(reasons) == len(set(reasons)), "logging reasons must be unique")
    required_reasons = {
        "configuration_invalid", "pcd_interval_out_of_range",
        "output_directory_failed", "core_start_failed", "startup_complete",
        "dds_loss_unknown", "input_adapter_rejected",
        "core_input_not_accepted", "input_reason_overwritten",
        "result_pool_exhausted",
        "caller_result_dropped", "output_queue_at_capacity",
        "session_started", "session_interrupted",
        "imu_initialization_completed", "no_effective_points",
        "frame_timing_quality", "map_statistics", "pcd_segment_saved",
        "pcd_frame_point_limit", "pcd_write_failed", "runtime_sink_failed",
        "event_fifo_overflow", "adapter_fault", "core_terminal_fault",
        "session_summary", "node_requested_shutdown",
        "external_context_shutdown", "shutdown_complete",
    }
    require(set(reasons) == required_reasons, "logging reason set differs")
    construction_reasons = {entry["reason"] for entry in events
                            if entry["thread"] == "construction"}
    require(construction_reasons == {
        "configuration_invalid", "pcd_interval_out_of_range",
        "output_directory_failed", "core_start_failed",
    }, "only pre-output-thread failures may log from construction")
    for entry in events:
        for field in ("trigger_source", "trigger", "level", "emission",
                      "sink", "thread", "session_reset"):
            require(field in entry,
                    "{} missing {}".format(entry["reason"], field))
        if entry["emission"] == "throttle":
            require(entry.get("throttle_key") and
                    type(entry.get("throttle_period_ms")) is int,
                    "{} throttle is incomplete".format(entry["reason"]))
        else:
            require("throttle_key" not in entry and
                    "throttle_period_ms" not in entry,
                    "{} has an unexpected throttle".format(entry["reason"]))


def verify_reference():
    """Run every green migration-reference integrity check."""
    verify_sha256sums()
    inventory = load_json("ros1_migration_inventory.json")
    interface = load_json("ros2_interface_expected.json")
    runtime = load_json("runtime_contract_expected.json")
    logging = load_json("logging_manifest.json")
    canonical = frozen_json(
        "test/data/sensor_frontend/ros1_interface_manifest.json")
    verify_source_inventory(inventory, canonical)
    verify_parameter_mapping(interface, canonical)
    verify_graph(interface)
    verify_runtime(runtime)
    verify_logging(logging)


def missing_production_files():
    """Return required ROS 2 production paths that do not yet exist."""
    return [relative for relative in PRODUCTION_FILES
            if not (REPOSITORY / relative).is_file()]


def parse_arguments():
    """Parse green-reference and explicit-red harness modes."""
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--reference-only", action="store_true")
    modes.add_argument("--expect-missing-production", action="store_true")
    return parser.parse_args()


def main():
    """Verify reference integrity, then apply the selected production gate."""
    arguments = parse_arguments()
    try:
        verify_reference()
        missing = missing_production_files()
        if arguments.reference_only:
            print("ROS2 adapter reference verification passed: 32 parameters, "
                  "8 topics, 11 result sink bits")
            return 0
        if arguments.expect_missing_production:
            require(tuple(missing) == PRODUCTION_FILES,
                    "expected every frozen production path to be absent; missing={}".format(
                        missing))
            print("Expected ROS2 production red state confirmed: {} required paths "
                  "are absent".format(len(missing)))
            return 0
        if missing:
            print("ROS2 adapter production verification failed: missing {} required "
                  "paths: {}".format(len(missing), ", ".join(missing)), file=sys.stderr)
            return 1
    except (AssertionError, KeyError, OSError, TypeError, ValueError) as error:
        print("ROS2 adapter reference verification failed: {}".format(error),
              file=sys.stderr)
        return 1
    print("ROS2 adapter production presence verification passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
