#!/usr/bin/env python3
"""Generate the frozen phase-3 mapping input, oracle, manifest, and hashes.

This task-1-only generator executes the guarded legacy reference target.  It
does not inspect or call the future MappingEngine and is deleted in task 1.5.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import tempfile
from pathlib import Path

from mapping_fixture_input_spec import INPUT_ROWS, build_inputs


BASELINE = "e780358802570641fdc8cfe1e3c03ad7e95429fe"
CONTROL_EXPECTED = """\
imu_exact_propagation\tprocess_action\tready
imu_exact_propagation\tprocessor_end_time_relation\texact_equal_lidar_end_time
imu_exact_propagation\tmapping_entry_eligible\t1
map_unbuilt_below_five\tmap_build\t0
map_unbuilt_below_five\tmeasurement_update\t0
map_unbuilt_below_five\tsuccess_output\t0
map_unbuilt_equal_five\tmap_build\t0
map_unbuilt_equal_five\tmeasurement_update\t0
map_unbuilt_equal_five\tsuccess_output\t0
map_unbuilt_build\tmap_build\t1
map_unbuilt_build\tmeasurement_update\t0
map_unbuilt_build\tsuccess_output\t0
map_built_below_five\tmap_build\t0
map_built_below_five\tmeasurement_update\t0
map_built_below_five\tsuccess_output\t0
map_built_success\tlegacy_stage\t0\tpre_update_log
map_built_success\tlegacy_stage\t1\tiekf_measurement_diagnostics
map_built_success\tlegacy_stage\t2\tpost_update_odometry_publish
map_built_success\tlegacy_stage\t3\tmap_incremental
map_built_success\tlegacy_stage\t4\tpath_cloud_pcd_statistics
"""
D3_EXPECTED = """\
d3_success_atomic\tcore_stage\t0\tpre_update_state_captured
d3_success_atomic\tcore_stage\t1\tiekf_measurement_diagnostics_captured
d3_success_atomic\tcore_stage\t2\tpost_update_state_and_current_covariance_captured
d3_success_atomic\tcore_stage\t3\tmap_commit_succeeded
d3_success_atomic\tcore_stage\t4\tsuccess_output_eligible
d3_success_atomic\tadapter_emit\t0\tpre_update_log
d3_success_atomic\tadapter_emit\t1\tiekf_measurement_diagnostics
d3_success_atomic\tadapter_emit\t2\tcurrent_odometry
d3_success_atomic\tadapter_emit\t3\tpath_cloud_pcd_statistics
d3_success_atomic\twall_clock_algorithm_side_effect_order_protected\t0
d3_precheck_fault\tstate_unchanged\t1
d3_precheck_fault\tmap_unchanged\t1
d3_precheck_fault\tsuccess_output_count\t0
d3_precheck_fault\tterminal_fault_diagnostic_count\t1
d3_precheck_fault\tcoordinator_latches_x\t1
d3_late_fault\tinternal_state_may_be_partially_modified\t1
d3_late_fault\talready_occurred_measurement_diagnostics_preserved\t1
d3_late_fault\tsuccess_output_count\t0
d3_late_fault\tterminal_fault_diagnostic_follows_occurred_diagnostics\t1
d3_late_fault\tcoordinator_latches_x\t1
d3_scratch\tallocation_size\tfeats_down_size
d3_scratch\tlogical_effective_size\teffct_feat_num
d3_scratch\tcompression_order\tlegacy_point_index_order
d3_scratch\tzero_effective\tinvalid_and_one_diagnostic_per_callback
d3_current_covariance\todometry_covariance_source\tcurrent_post_update_filter_covariance
d3_current_covariance\tlegacy_one_frame_lag_preserved\t0
d3_static_root\tbefore_repeated_build\trelease_previous_sentinel
d3_static_root\tat_destruction\trelease_final_sentinel
d3_static_root\tquery_delete_insert_results_changed\t0
d3_result_view\tvalid_until\tnext_process_call_or_engine_destruction
d3_result_view\truntime_generation_guard\t0
"""


def sha256_file(path: Path) -> str:
    """Return the lowercase SHA-256 digest for one file."""

    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_text(path: Path, text: str) -> None:
    """Write deterministic UTF-8 text with LF endings."""

    path.write_text(text, encoding="utf-8", newline="\n")


def legacy_case(
    case_id: str,
    expected_file: str,
    prefixes: list[str],
    coverage: list[str],
) -> dict[str, object]:
    """Build one compact legacy-equivalence case entry."""

    return {
        "id": case_id,
        "oracle_kind": "legacy_equivalence",
        "input_file": "normal_equivalence_input.json",
        "expected_file": expected_file,
        "expected_prefixes": prefixes,
        "coverage": coverage,
    }


def d3_case(
    case_id: str,
    decision_ids: list[str],
    prefixes: list[str],
    coverage: list[str],
) -> dict[str, object]:
    """Build one approved contract-only case without a fake legacy oracle."""

    return {
        "id": case_id,
        "oracle_kind": "d3_contract_only",
        "decision_ids": decision_ids,
        "expected_file": "d3_contract_expected.tsv",
        "expected_prefixes": prefixes,
        "coverage": coverage,
    }


def build_cases() -> list[dict[str, object]]:
    """Return the complete normal-domain and D3-only case inventory."""

    reference = "legacy_equivalence_expected.tsv"
    control = "legacy_control_flow_expected.tsv"
    cases = [
        legacy_case("imu_exact_propagation", control, ["imu_exact_propagation"], ["imu_exact_propagation"]),
        legacy_case("transform_nonidentity", reference, ["transform_direct", "transform_global", "transform_world_cloud", "transform_body_cloud", "transform_pose"], ["output_transform", "pose_quaternion"]),
        legacy_case("scan_below_five", reference, ["downsample_below_five"], ["scan_below_five", "pcl_metadata"]),
        legacy_case("scan_equal_five", reference, ["downsample_equal_five"], ["scan_equal_five", "pcl_metadata"]),
        legacy_case("scan_ordinary", reference, ["downsample_ordinary"], ["scan_ordinary", "pcl_metadata"]),
        legacy_case("scan_near_capacity", reference, ["downsample_near_capacity"], ["scan_near_capacity", "pcl_metadata"]),
        legacy_case("tree_sequence", reference, ["tree_build", "tree_query", "tree_deleted", "tree_after_delete", "tree_add_return", "tree_after_add"], ["neighbor_order_distance", "tree_build_delete_insert"]),
        legacy_case("local_initialize", reference, ["local_initialize"], ["map_unbuilt", "local_map_initialize"]),
        legacy_case("local_no_move", reference, ["local_no_move"], ["map_built_no_move"]),
        legacy_case("local_single_axis", reference, ["local_single_axis"], ["local_map_single_axis"]),
        legacy_case("local_multi_axis", reference, ["local_multi_axis"], ["local_map_multi_axis"]),
        legacy_case("local_round_trip", reference, ["local_round_trip_out", "local_round_trip_home"], ["local_map_continuous_round_trip"]),
        legacy_case("measurement_neighbor_insufficient", reference, ["measurement_neighbor_insufficient"], ["neighbor_insufficient", "selection_flag"]),
        legacy_case("measurement_distance_reject", reference, ["measurement_distance_reject"], ["neighbor_distance_reject", "plane_residual_weight"]),
        legacy_case("measurement_plane_reject", reference, ["measurement_plane_reject"], ["plane_fit_reject", "plane_residual_weight"]),
        legacy_case("measurement_weight_reject", reference, ["measurement_weight_reject"], ["residual_weight_reject", "plane_residual_weight"]),
        legacy_case("measurement_valid_extrinsic_on", reference, ["measurement_valid_extrinsic_on"], ["valid_plane", "extrinsic_on", "h_and_hx"]),
        legacy_case("measurement_valid_extrinsic_off", reference, ["measurement_valid_extrinsic_off"], ["valid_plane", "extrinsic_off", "h_and_hx"]),
        legacy_case("iekf_single_call", reference, ["iekf_single_call"], ["iekf_single_model_call", "complete_x_p"]),
        legacy_case("iekf_converged", reference, ["iekf_converged"], ["iekf_multiple_model_calls", "iekf_converged", "complete_x_p"]),
        legacy_case("iekf_max_iterations", reference, ["iekf_max_iterations"], ["iekf_max_iterations", "complete_x_p"]),
        legacy_case("iekf_no_effective", reference, ["iekf_no_effective"], ["iekf_no_effective_diagnostic", "complete_x_p"]),
        legacy_case("incremental_downsample", reference, ["incremental_downsample"], ["insertion_downsample"]),
        legacy_case("incremental_no_downsample", reference, ["incremental_no_downsample"], ["insertion_no_downsample"]),
    ]
    for case_id, coverage in (
        ("map_unbuilt_below_five", ["map_unbuilt", "scan_below_five"]),
        ("map_unbuilt_equal_five", ["map_unbuilt", "scan_equal_five"]),
        ("map_unbuilt_build", ["map_unbuilt", "map_initial_build"]),
        ("map_built_below_five", ["map_built", "scan_below_five"]),
        ("map_built_success", ["legacy_frame_stage_order"]),
    ):
        cases.append(legacy_case(case_id, control, [case_id], coverage))
    cases.extend(
        [
            d3_case("d3_success_atomic", ["D3-5", "D3-9"], ["d3_success_atomic"], ["success_atomicity", "logical_event_order"]),
            d3_case("d3_precheck_fault", ["D3-5", "D3-9"], ["d3_precheck_fault"], ["precheck_fault_strong_guarantee"]),
            d3_case("d3_late_fault", ["D3-5", "D3-9"], ["d3_late_fault"], ["late_fault_output_suppression"]),
            d3_case("d3_scratch", ["D3-10"], ["d3_scratch"], ["scratch_logical_size"]),
            d3_case(
                "d3_current_covariance",
                ["D3-11"],
                [
                    "d3_current_covariance",
                    "d3_current_covariance_iekf_single_call",
                    "d3_current_covariance_iekf_converged",
                    "d3_current_covariance_iekf_max_iterations",
                ],
                ["current_odometry_covariance"],
            ),
            d3_case("d3_static_root", ["D3-12"], ["d3_static_root"], ["static_root_ownership"]),
            d3_case("d3_result_view", ["D3-4"], ["d3_result_view"], ["result_view_lifetime"]),
        ]
    )
    return cases


def build_manifest() -> dict[str, object]:
    """Build the field, tolerance, unit, category, and case contract."""

    return {
        "schema_version": 1,
        "planning_baseline": BASELINE,
        "oracle_stabilization": {
            "D3-10": "resize only two effective-point scratch buffers before indexed writes",
            "D3-11": "listed only as d3_contract_only; current covariance is an approved visible difference",
            "D3-12": "release replaced/final STATIC_ROOT_NODE sentinels only",
        },
        "fixture_format": {
            "encoding": "UTF-8",
            "line_endings": "LF",
            "locale": "C",
            "float_format": "scientific max_digits10",
            "sha256_excludes": ["SHA256SUMS"],
        },
        "files": {
            "input": ["normal_equivalence_input.json", "normal_equivalence_input.tsv"],
            "legacy_expected": ["legacy_equivalence_expected.tsv", "legacy_control_flow_expected.tsv"],
            "contract_expected": ["d3_contract_expected.tsv"],
            "source_characterization": ["legacy_characterization.json"],
        },
        "comparison_fields": {
            "integer_boolean_string_and_order": {"mode": "exact"},
            "point_and_cloud_float": {"unit": "metre_or_source_field", "absolute": 1e-6, "relative": 1e-6},
            "squared_neighbor_distance": {"unit": "metre_squared", "absolute": 1e-6, "relative": 1e-6},
            "plane_residual_weight_h_hx": {"unit": "formula_native", "absolute": 1e-6, "relative": 1e-6},
            "state_rotation_and_translation": {"unit": "SI_or_radian", "absolute": 1e-9, "relative": 1e-9},
            "covariance": {"unit": "state_component_product", "absolute": 1e-9, "relative": 1e-9},
        },
        "ordering": {
            "reference_harness_openmp_threads": 1,
            "production_openmp_contract": "same per-index values and compression order; wall-clock scheduling excluded",
            "ikdtree_query_order": "exact",
            "whole_tree_serialization": "canonical point-field sort",
        },
        "cases": build_cases(),
    }


def generate(arguments: argparse.Namespace) -> None:
    """Generate all data in isolation, then copy the complete set to output."""

    output_directory = arguments.output_dir.resolve()
    output_directory.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="fast_lio_mapping_fixture_") as raw:
        staging = Path(raw)
        environment = os.environ.copy()
        environment["OMP_NUM_THREADS"] = "1"
        subprocess.run(
            [
                str(arguments.reference_executable.resolve()),
                str(staging / "raw_reference.tsv"),
            ],
            check=True,
            env=environment,
        )
        rows = ["case_id\trecord_kind\tparameters"]
        rows.extend("\t".join(row) for row in INPUT_ROWS)
        write_text(staging / "normal_equivalence_input.tsv", "\n".join(rows) + "\n")
        write_text(
            staging / "normal_equivalence_input.json",
            json.dumps(build_inputs(BASELINE), indent=2, ensure_ascii=False) + "\n",
        )
        write_text(staging / "legacy_control_flow_expected.tsv", CONTROL_EXPECTED)
        raw_lines = (staging / "raw_reference.tsv").read_text(
            encoding="utf-8"
        ).splitlines()
        d3_numeric = [line for line in raw_lines if line.startswith("d3_")]
        legacy_numeric = [line for line in raw_lines if not line.startswith("d3_")]
        write_text(
            staging / "legacy_equivalence_expected.tsv",
            "\n".join(legacy_numeric) + "\n",
        )
        write_text(
            staging / "d3_contract_expected.tsv",
            D3_EXPECTED + "\n".join(d3_numeric) + "\n",
        )
        (staging / "raw_reference.tsv").unlink()
        write_text(
            staging / "case_manifest.json",
            json.dumps(build_manifest(), indent=2, ensure_ascii=False) + "\n",
        )
        (staging / "legacy_characterization.json").write_bytes(
            arguments.characterization.read_bytes()
        )
        data_files = sorted(path for path in staging.iterdir() if path.is_file())
        checksum_lines = [
            f"{sha256_file(path)}  {path.name}" for path in data_files
        ]
        write_text(staging / "SHA256SUMS", "\n".join(checksum_lines) + "\n")
        for path in sorted(staging.iterdir()):
            (output_directory / path.name).write_bytes(path.read_bytes())


def parse_arguments() -> argparse.Namespace:
    """Parse the guarded reference executable and explicit data paths."""

    repository = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference-executable", required=True, type=Path)
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument(
        "--characterization",
        type=Path,
        default=repository / "test/data/mapping_engine/legacy_characterization.json",
    )
    return parser.parse_args()


def main() -> int:
    """Generate one deterministic fixture directory."""

    arguments = parse_arguments()
    generate(arguments)
    print(f"mapping fixtures generated: {arguments.output_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
