"""Strict schema for phase-two D2 contract-only fixture cases.

Contract:
    ``validate_case(case)`` accepts one decoded ``d2_contract_only`` case from
    ``case_manifest.json`` and returns ``None``.  It rejects unknown case IDs,
    fields, reordered events/assertions, type changes, non-finite numbers, and
    duplicate assertion keys or variants with ``D2ContractSchemaError``.
    ``D2_CONTRACT_CASE_IDS`` exposes the complete canonical case inventory.

Example:
    ``validate_case(next(case for case in manifest["cases"]
    if case["id"] == "capacity_exact_limits"))``

Boundary:
    This module validates declarative D2 decisions only.  It must not execute,
    emulate, or provide an alternate entry point to the legacy ROS1 harness.
"""

import math
from typing import Any, Dict, Iterable, Mapping, Sequence, Tuple

__all__ = [
    "D2_CONTRACT_CASE_IDS",
    "D2ContractSchemaError",
    "validate_case",
]


class D2ContractSchemaError(ValueError):
    """Report a D2-only fixture that does not match its registered contract."""


def _case(
    decisions: Sequence[str],
    initial: Mapping[str, Any],
    events: Sequence[Mapping[str, Any]],
    assertions: Sequence[Tuple[str, Any]],
) -> Dict[str, Any]:
    """Build one canonical case while preserving every contract field order."""
    return {
        "oracle_kind": "d2_contract_only",
        "decision_ids": list(decisions),
        "initial_state": dict(initial),
        "events": [dict(event) for event in events],
        "expected_assertions": [
            {"key": key, "value": value} for key, value in assertions
        ],
    }


_CASE_SPECS = {
    "capacity_exact_limits": _case(
        ("D2-1",),
        {"profile": "startup", "pending": False, "epoch_id": 0},
        (
            {
                "kind": "fill_to_limits",
                "lidar_frames_including_pending": 20,
                "points_per_frame": 80000,
                "points_including_pending": 400000,
                "imu_samples": 1000,
            },
        ),
        (
            ("limits_accepted_inclusive", True),
            ("pending_counts_toward_lidar_and_points", True),
            ("new_ros_parameters", []),
        ),
    ),
    "lidar_overflow_policy": _case(
        ("D2-1", "D2-2", "D2-5"),
        {
            "profile": "frontend_full_with_pending",
            "processor_received_group": True,
            "epoch_id": 7,
        },
        (
            {
                "kind": "push_lidar_capacity",
                "point_count": 20000,
                "fits_after_oldest_eviction": True,
            },
            {"kind": "push_lidar_capacity", "point_count": 80001},
        ),
        (
            ("pending_preserved", True),
            ("eviction_unit", "oldest_complete_unprocessed_frame"),
            ("oversize_trigger", "rejected"),
            ("post_start_eviction_or_rejection", "X"),
            ("imu_trim_anchor", "last_successfully_removed_group_end"),
            ("imu_needed_by_next_frame_preserved", True),
        ),
    ),
    "imu_1001_new_epoch": _case(
        ("D2-3", "D2-5"),
        {
            "profile": "imu_queue_at_1000",
            "processor_received_group": True,
            "epoch_id": 3,
        },
        ({"kind": "push_imu", "ordinal": 1001, "raw_time_seconds": 20.0},),
        (
            ("frontend_action", "F"),
            ("epoch_id", 4),
            ("new_epoch_first_imu_ordinal", 1001),
            ("old_frontend_state_cleared_atomically", True),
            ("coordinator_action", "X"),
            ("configuration_preserved_across_epoch", True),
            ("cumulative_counters_preserved_across_epoch", True),
            ("trigger_invocation_count", 1),
            ("trigger_reason", "imu_capacity"),
        ),
    ),
    "raw_time_and_gap_boundaries": _case(
        ("D2-4",),
        {"profile": "fixed_offset", "fixed_offset_seconds": 0.25, "epoch_id": 1},
        (
            {"kind": "push_equal_raw_imu_time", "delta_seconds": 0.0},
            {"kind": "push_imu_gap", "delta_seconds": 0.020001},
            {"kind": "push_imu_gap", "delta_seconds": 0.0200010001},
        ),
        (
            ("equal_raw_time", "accepted_same_epoch"),
            ("closed_gap_boundary_seconds", 0.020001),
            ("greater_gap_action", "F"),
            ("fixed_corrected_formula", "raw-fixed_offset"),
            ("other_F_clears_auto_offset", True),
            ("other_F_returns_to_fixed_mode", True),
            ("gap_trigger_imu_is_new_epoch_first_sample", True),
            ("gap_trigger_imu_corrected_formula", "raw-fixed_offset"),
        ),
    ),
    "self_sync_epoch_reset": _case(
        ("D2-4", "D2-5"),
        {
            "profile": "self_sync_not_established",
            "processor_received_group": False,
            "epoch_id": 0,
        },
        (
            {
                "kind": "push_lidar_self_sync",
                "raw_time_seconds": 101.0,
                "latest_corrected_imu_time_seconds": 100.0,
            },
            {
                "kind": "push_lidar_self_sync",
                "raw_time_seconds": 101.000000001,
                "latest_corrected_imu_time_seconds": 100.0,
            },
        ),
        (
            ("exact_one_second_establishes", False),
            ("greater_than_one_second_action", "F"),
            ("auto_offset_formula", "lidar_raw+0.1-latest_corrected_imu"),
            ("corrected_formula_after_establishment", "raw+auto_offset"),
            ("trigger_lidar_is_new_epoch_first_frame", True),
        ),
    ),
    "pause_same_epoch": _case(
        ("D2-4", "D2-5"),
        {
            "profile": "processing_started",
            "processor_received_group": True,
            "epoch_id": 4,
        },
        (
            {"kind": "transport_pause"},
            {
                "kind": "resume",
                "raw_times_monotonic": True,
                "max_adjacent_imu_interval_seconds": 0.02,
            },
        ),
        (
            ("pause_result", "not_ready"),
            ("epoch_id_after_resume", 4),
            ("processor_state_preserved", True),
        ),
    ),
    "post_start_fault_latch": _case(
        ("D2-5",),
        {
            "profile": "processing_started",
            "processor_received_group": True,
            "fault_latched": False,
        },
        (
            {
                "kind": "parameterized_discontinuity",
                "variants": [
                    "epoch_interrupt",
                    "input_rejection",
                    "input_eviction",
                    "capacity_discontinuity",
                    "rollback",
                    "imu_gap",
                    "processor_fault",
                    "group_epoch_mismatch",
                    "processed_end_missing",
                    "processed_end_mismatch",
                ],
            },
        ),
        (
            ("coordinator_action_each_variant", "X"),
            ("next_group_fetch_allowed", False),
            ("ekf_and_map_objects_preserved", True),
        ),
    ),
    "no_production_c": _case(
        ("D2-5",),
        {"profile": "interface_inspection"},
        ({"kind": "inspect_public_and_internal_interfaces"},),
        (
            ("production_c_route_count", 0),
            ("runtime_reset_api_count", 0),
            ("boundary_imu_or_resume_time_result_fields", []),
        ),
    ),
    "imu_initial_state_threshold": _case(
        ("D2-6",),
        {
            "profile": "processor_fresh",
            "previous_imu_present": False,
            "previous_lidar_end_present": False,
        },
        (
            {
                "kind": "initialize_with_valid_imu_samples",
                "cumulative_sample_count": 10,
            },
            {"kind": "next_valid_group"},
        ),
        (
            ("mean_acc", [0.0, 0.0, -1.0]),
            ("mean_gyr_angvel_last_acc_s_last", "all_zero"),
            (
                "initial_covariance_defaults",
                {"acc": 0.1, "gyr": 0.1, "acc_bias": 0.0001, "gyr_bias": 0.0001},
            ),
            ("tenth_sample_group_result", "initializing"),
            ("tenth_sample_processed_end_valid", False),
            ("next_group_first_possible_result", "propagated_to_end"),
        ),
    ),
    "imu_valid_single_and_empty_cloud": _case(
        ("D2-6",),
        {
            "profile": "processor_initialized_with_anchors",
            "previous_imu_present": True,
            "previous_lidar_end_present": True,
        },
        (
            {
                "kind": "process_group",
                "current_imu_samples": 1,
                "retained_pair_valid": True,
                "pair_dt_seconds": 0.0,
                "lidar_pointer_present": True,
                "lidar_point_count": 0,
            },
        ),
        (
            ("result", "propagated_to_end"),
            ("dt_zero_legal", True),
            ("anchors_updated", True),
        ),
    ),
    "imu_fault_preflight": _case(
        ("D2-6",),
        {"profile": "snapshot_for_no_mutation_check"},
        (
            {
                "kind": "parameterized_processor_input",
                "variants": [
                    "empty_imu",
                    "null_lidar",
                    "missing_previous_imu",
                    "missing_previous_lidar_end",
                    "nonfinite_time",
                    "nonfinite_imu",
                    "nonfinite_configuration",
                    "negative_covariance_configuration",
                    "lidar_end_before_begin",
                    "zero_mean_acceleration",
                    "no_valid_interval_after_prepend",
                ],
            },
        ),
        (
            ("result_each_variant", "fault"),
            ("processed_end_valid_each_variant", False),
            (
                "processor_ekf_cache_output_unchanged_for_preflight_faults",
                True,
            ),
        ),
    ),
    "equal_end_current_group": _case(
        ("D2-7",),
        {"profile": "frontend_ready", "lidar_end_time_seconds": 30.1},
        (
            {
                "kind": "group_with_queue_front_equal_imu",
                "corrected_imu_time_seconds": 30.1,
            },
            {
                "kind": "group_with_earlier_then_equal_imu",
                "corrected_imu_times_seconds": [30.05, 30.1],
            },
        ),
        (
            ("queue_front_equal_owner", "current_group"),
            ("earlier_then_equal_owner", "current_group"),
        ),
    ),
    "stable_equal_offsets": _case(
        ("D2-8",),
        {"profile": "point_sequence"},
        (
            {
                "kind": "sort_offsets",
                "offsets_ms": [2.0, 1.0, 3.0, 1.0, 0.0, 1.0],
                "identities": [20, 10, 30, 11, 0, 12],
            },
        ),
        (
            ("sorted_equal_identity_order", [10, 11, 12]),
            ("algorithm", "stable_sort_by_offset"),
        ),
    ),
    "imu_txt_removed": _case(
        ("D2-9",),
        {
            "profile": "initialization_about_to_finish",
            "runtime_output_directory": "writable",
        },
        ({"kind": "finish_imu_initialization"},),
        (
            ("imu_txt_created", False),
            ("core_or_ros1_imu_log_path_field", False),
            ("canonical_interface_difference", "D2-9"),
        ),
    ),
    "same_spin_event_priority": _case(
        ("D2-4", "D2-5"),
        {"profile": "processing_started", "epoch_id": 8},
        (
            {
                "kind": "same_spin_once",
                "frontend_events": ["imu_gap_F", "input_rejection_X"],
            },
        ),
        (
            ("events_counted_separately", True),
            ("latest_epoch_retained", True),
            ("final_action", "X"),
        ),
    ),
    "startup_selfsync_window": _case(
        ("D2-5", "D2-6"),
        {"profile": "startup", "processor_received_group": False},
        (
            {"kind": "self_sync_F_before_processor_group"},
            {"kind": "first_processor_group", "result": "initializing"},
            {"kind": "self_sync_F_after_initializing"},
        ),
        (
            ("first_F_allowed_to_continue", True),
            ("initializing_closes_startup_window", True),
            ("later_F_coordinator_action", "X"),
        ),
    ),
    "nonfinite_preflight": _case(
        ("D2-4", "D2-6"),
        {"profile": "finite_snapshot", "processor_received_group": True},
        (
            {
                "kind": "parameterized_nonfinite_input",
                "variants": [
                    "raw_imu_time_nan",
                    "raw_imu_time_positive_infinity",
                    "lidar_time_negative_infinity",
                    "imu_acceleration_nan",
                    "imu_angular_velocity_positive_infinity",
                    "fixed_offset_nan",
                    "auto_offset_negative_infinity",
                    "imu_covariance_nan",
                ],
            },
        ),
        (
            ("rejected_before_state_mutation", True),
            ("rejection_counter_incremented", True),
            ("post_start_coordinator_action", "X"),
        ),
    ),
    "successful_processed_end": _case(
        ("D2-5", "D2-6"),
        {"profile": "processor_initialized_with_anchors", "epoch_id": 2},
        ({"kind": "process_valid_group", "lidar_end_time_seconds": 40.08},),
        (
            ("result", "propagated_to_end"),
            ("processed_end_time_seconds", 40.08),
            ("anchors_commit_order", "after_successful_frame_end_predict"),
        ),
    ),
}

D2_CONTRACT_CASE_IDS = tuple(_CASE_SPECS)


def _raise(path: str, message: str) -> None:
    """Raise a schema error with a stable field path for diagnostics."""
    raise D2ContractSchemaError(f"{path}: {message}")


def _validate_finite(value: Any, path: str) -> None:
    """Reject every non-finite numeric value before exact schema comparison."""
    if type(value) is float and not math.isfinite(value):
        _raise(path, "non-finite numbers are forbidden")
    if isinstance(value, dict):
        for key, child in value.items():
            _validate_finite(child, f"{path}.{key}")
    elif isinstance(value, list):
        for index, child in enumerate(value):
            _validate_finite(child, f"{path}[{index}]")


def _validate_unique(values: Iterable[Any], path: str) -> None:
    """Reject duplicate scalar values without accepting bool as an integer."""
    typed_values = [(type(value), value) for value in values]
    for index, value in enumerate(typed_values):
        if value in typed_values[:index]:
            _raise(path, "duplicate values are forbidden")


def _validate_no_list_duplicates(case: Mapping[str, Any]) -> None:
    """Reject duplicate assertion keys and event variants explicitly."""
    assertions = case.get("expected_assertions")
    if isinstance(assertions, list):
        keys = [
            assertion.get("key")
            for assertion in assertions
            if isinstance(assertion, dict) and "key" in assertion
        ]
        _validate_unique(keys, "case.expected_assertions.keys")
    events = case.get("events")
    if not isinstance(events, list):
        return
    for index, event in enumerate(events):
        if isinstance(event, dict) and isinstance(event.get("variants"), list):
            _validate_unique(event["variants"], f"case.events[{index}].variants")


def _validate_exact(actual: Any, expected: Any, path: str) -> None:
    """Compare recursively with exact types, fields, ordering, and token values."""
    if type(actual) is not type(expected):
        _raise(
            path,
            f"expected {type(expected).__name__}, got {type(actual).__name__}",
        )
    if isinstance(expected, dict):
        actual_keys = list(actual)
        expected_keys = list(expected)
        if actual_keys != expected_keys:
            _raise(path, f"expected fields {expected_keys!r}, got {actual_keys!r}")
        for key in expected_keys:
            _validate_exact(actual[key], expected[key], f"{path}.{key}")
        return
    if isinstance(expected, list):
        if len(actual) != len(expected):
            _raise(path, f"expected {len(expected)} items, got {len(actual)}")
        for index, (actual_item, expected_item) in enumerate(zip(actual, expected)):
            _validate_exact(actual_item, expected_item, f"{path}[{index}]")
        return
    if actual != expected:
        _raise(path, f"expected {expected!r}, got {actual!r}")


def validate_case(case: Mapping[str, Any]) -> None:
    """Validate one D2-only case against its exact case-ID contract."""
    if not isinstance(case, dict):
        _raise("case", "expected an object")
    case_id = case.get("id")
    if type(case_id) is not str or case_id not in _CASE_SPECS:
        _raise("case.id", f"unknown D2 contract case {case_id!r}")
    _validate_finite(case, "case")
    _validate_no_list_duplicates(case)
    expected = {"id": case_id, **_CASE_SPECS[case_id]}
    _validate_exact(case, expected, "case")
