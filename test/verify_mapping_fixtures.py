#!/usr/bin/env python3
"""Validate phase-3 mapping fixture hashes, schema, fields, and coverage."""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
from collections import Counter
from pathlib import Path


BASELINE = "e780358802570641fdc8cfe1e3c03ad7e95429fe"
REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
REQUIRED_COVERAGE = {
    "imu_exact_propagation",
    "scan_below_five",
    "scan_equal_five",
    "scan_ordinary",
    "scan_near_capacity",
    "map_unbuilt",
    "map_built_no_move",
    "local_map_single_axis",
    "local_map_multi_axis",
    "local_map_continuous_round_trip",
    "neighbor_insufficient",
    "neighbor_distance_reject",
    "plane_fit_reject",
    "residual_weight_reject",
    "valid_plane",
    "extrinsic_on",
    "extrinsic_off",
    "insertion_downsample",
    "insertion_no_downsample",
    "iekf_single_model_call",
    "iekf_multiple_model_calls",
    "iekf_no_effective_diagnostic",
    "iekf_converged",
    "iekf_max_iterations",
    "complete_x_p",
    "pcl_metadata",
    "neighbor_order_distance",
    "plane_residual_weight",
    "h_and_hx",
    "output_transform",
    "pose_quaternion",
    "logical_event_order",
    "current_odometry_covariance",
    "static_root_ownership",
}


def sha256_file(path: Path) -> str:
    """Return the lowercase SHA-256 digest for one file."""

    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def parse_checksums(data_directory: Path) -> dict[str, str]:
    """Parse and verify the non-recursive SHA256SUMS file set."""

    checksums: dict[str, str] = {}
    for line in (data_directory / "SHA256SUMS").read_text(
        encoding="utf-8"
    ).splitlines():
        digest, separator, name = line.partition("  ")
        if separator != "  " or len(digest) != 64 or not name:
            raise ValueError(f"malformed SHA256SUMS row: {line}")
        if name == "SHA256SUMS" or name in checksums or "/" in name:
            raise ValueError(f"invalid SHA256SUMS member: {name}")
        checksums[name] = digest

    actual_files = {
        path.name
        for path in data_directory.iterdir()
        if path.is_file() and path.name != "SHA256SUMS"
    }
    if set(checksums) != actual_files:
        raise ValueError(
            f"SHA256SUMS set {sorted(checksums)} != files {sorted(actual_files)}"
        )
    for name, expected in checksums.items():
        actual = sha256_file(data_directory / name)
        if actual != expected:
            raise ValueError(f"{name}: SHA-256 {actual} != {expected}")
    return checksums


def load_sections(path: Path) -> Counter[str]:
    """Count first-column section keys in one TSV expected file."""

    counts: Counter[str] = Counter()
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line:
            raise ValueError(f"{path.name}: blank expected row")
        counts[line.split("\t", 1)[0]] += 1
    return counts


def load_rows(path: Path) -> dict[str, list[list[str]]]:
    """Group TSV fields after the first column by section key."""

    rows: dict[str, list[list[str]]] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        fields = line.split("\t")
        rows.setdefault(fields[0], []).append(fields[1:])
    return rows


def require_single_row(
    rows: dict[str, list[list[str]]],
    section: str,
    expected: list[str],
) -> None:
    """Require one exact summary row proving that a branch was exercised."""

    actual = rows.get(section)
    if actual != [expected]:
        raise ValueError(f"{section}: rows {actual} != {[expected]}")


def validate_tolerances(manifest: dict[str, object]) -> None:
    """Require exact fields or explicit nonnegative abs/relative tolerances."""

    fields = manifest["comparison_fields"]
    required = {
        "integer_boolean_string_and_order",
        "point_and_cloud_float",
        "squared_neighbor_distance",
        "plane_residual_weight_h_hx",
        "state_rotation_and_translation",
        "covariance",
    }
    if set(fields) != required:
        raise ValueError("comparison field inventory changed")
    for name, specification in fields.items():
        if specification.get("mode") == "exact":
            continue
        if not specification.get("unit"):
            raise ValueError(f"{name}: unit missing")
        for tolerance in ("absolute", "relative"):
            value = specification.get(tolerance)
            if not isinstance(value, (int, float)) or value < 0:
                raise ValueError(f"{name}: invalid {tolerance} tolerance")


def validate_inputs(data_directory: Path, case_ids: set[str]) -> None:
    """Require complete JSON inputs plus a compact one-row case index."""

    lines = (data_directory / "normal_equivalence_input.tsv").read_text(
        encoding="utf-8"
    ).splitlines()
    if lines[0] != "case_id\trecord_kind\tparameters":
        raise ValueError("normal input header changed")
    input_ids = [line.split("\t", 1)[0] for line in lines[1:]]
    if len(input_ids) != len(set(input_ids)):
        raise ValueError("duplicate normal input case")
    if set(input_ids) != case_ids:
        raise ValueError("normal input index and legacy cases differ")
    near_capacity = next(
        line for line in lines if line.startswith("scan_near_capacity\t")
    )
    if "count=79999" not in near_capacity or len(lines) >= 100:
        raise ValueError("near-capacity input must stay procedural and compact")

    input_path = data_directory / "normal_equivalence_input.json"
    inputs = json.loads(input_path.read_text(encoding="utf-8"))
    if inputs["schema_version"] != 1 or inputs["planning_baseline"] != BASELINE:
        raise ValueError("normal input schema or baseline changed")
    if inputs["point_fields"] != [
        "x",
        "y",
        "z",
        "intensity",
        "normal_x",
        "normal_y",
        "normal_z",
        "curvature",
    ]:
        raise ValueError("normal input point field order changed")
    if set(inputs["cases"]) != case_ids:
        raise ValueError("complete JSON input and legacy cases differ")
    near_input = inputs["cases"]["scan_near_capacity"]
    if (
        near_input["generator"] != "repeat_point"
        or near_input["count"] != 79999
        or "points" in near_input
        or input_path.stat().st_size >= 50000
    ):
        raise ValueError("near-capacity JSON input is not compact procedural data")
    if len(inputs["cases"]["tree_sequence"]["build_points"]) != 7:
        raise ValueError("tree sequence input is incomplete")
    imu_input = inputs["cases"]["imu_exact_propagation"]
    source_fixture = (
        REPOSITORY_ROOT
        / "test/data/mapping_engine"
        / imu_input["source_fixture"]
    ).resolve()
    if sha256_file(source_fixture) != imu_input["source_fixture_sha256"]:
        raise ValueError("referenced exact-propagation input fixture changed")
    if len(
        inputs["cases"]["measurement_valid_extrinsic_on"]["map_points"]
    ) != 20:
        raise ValueError("measurement plane input is incomplete")
    if len(inputs["cases"]["local_round_trip"]["warmup_positions"]) != 3:
        raise ValueError("round-trip local-map history is incomplete")
    for case_id in (
        "iekf_single_call",
        "iekf_converged",
        "iekf_max_iterations",
        "iekf_no_effective",
    ):
        covariance = inputs["cases"][case_id]["initial_covariance"]
        if covariance["dimension"] != 23:
            raise ValueError(f"{case_id}: full covariance input missing")


def validate_cases(
    manifest: dict[str, object],
    data_directory: Path,
) -> None:
    """Validate categories, expected prefixes, uniqueness, and coverage."""

    sections = {
        name: load_sections(data_directory / name)
        for name in (
            "legacy_equivalence_expected.tsv",
            "legacy_control_flow_expected.tsv",
            "d3_contract_expected.tsv",
        )
    }
    seen: set[str] = set()
    legacy_ids: set[str] = set()
    coverage: set[str] = set()
    for case in manifest["cases"]:
        case_id = case["id"]
        if case_id in seen:
            raise ValueError(f"duplicate case id: {case_id}")
        seen.add(case_id)
        coverage.update(case["coverage"])
        oracle_kind = case["oracle_kind"]
        expected_file = case["expected_file"]
        if oracle_kind == "legacy_equivalence":
            legacy_ids.add(case_id)
            if expected_file == "d3_contract_expected.tsv":
                raise ValueError(f"{case_id}: legacy case points to D3 contract")
        elif oracle_kind == "d3_contract_only":
            if expected_file != "d3_contract_expected.tsv":
                raise ValueError(f"{case_id}: D3 case has fake legacy expected")
            if not case.get("decision_ids"):
                raise ValueError(f"{case_id}: D3 decision IDs missing")
        else:
            raise ValueError(f"{case_id}: unknown oracle kind {oracle_kind}")
        available = sections[expected_file]
        for prefix in case["expected_prefixes"]:
            if not any(section.startswith(prefix) for section in available):
                raise ValueError(f"{case_id}: expected prefix missing: {prefix}")

    missing = REQUIRED_COVERAGE - coverage
    if missing:
        raise ValueError(f"required coverage missing: {sorted(missing)}")
    validate_inputs(data_directory, legacy_ids)


def require_count(
    sections: Counter[str],
    section: str,
    expected: int,
) -> None:
    """Require an exact record count for one complete matrix/vector field."""

    actual = sections[section]
    if actual != expected:
        raise ValueError(f"{section}: count {actual} != {expected}")


def validate_branch_hits(data_directory: Path) -> None:
    """Require all named downsample, rejection, update, map, and D3 branches."""

    rows = load_rows(data_directory / "legacy_equivalence_expected.tsv")
    for section, expected in {
        "downsample_below_five_counts": ["4", "4"],
        "downsample_equal_five_counts": ["5", "5"],
        "downsample_ordinary_counts": ["8", "5"],
        "downsample_near_capacity_counts": ["79999", "1"],
        "tree_build_counts": ["7", "7", "7"],
        "tree_query_count": ["5"],
        "tree_deleted": ["2"],
        "tree_after_delete_counts": ["7", "5", "5"],
        "tree_after_add_counts": ["9", "7", "7"],
        "local_initialize_summary": ["0", "0"],
        "local_no_move_summary": ["0", "0"],
        "local_single_axis_summary": ["3", "1"],
        "local_multi_axis_summary": ["3", "2"],
        "measurement_neighbor_insufficient_result": ["0", "0", "1", "0", "0", "0"],
        "measurement_distance_reject_result": ["0", "0", "1", "0", "0", "0"],
        "measurement_plane_reject_result": ["0", "0", "1", "0", "0", "0"],
        "measurement_weight_reject_result": ["0", "0", "1", "0", "0", "0"],
        "measurement_valid_extrinsic_on_result": ["1", "3", "0", "3", "3", "12"],
        "measurement_valid_extrinsic_off_result": ["1", "3", "0", "3", "3", "12"],
        "iekf_single_call_summary": ["1", "3", "0"],
        "iekf_converged_summary": ["2", "3", "0"],
        "iekf_max_iterations_summary": ["3", "3", "0"],
        "iekf_no_effective_summary": ["1", "0", "1"],
        "incremental_downsample_tree_counts": ["2", "1", "1"],
        "incremental_no_downsample_tree_counts": ["2", "2", "2"],
    }.items():
        require_single_row(rows, section, expected)

    require_single_row(
        rows,
        "measurement_neighbor_insufficient_plane",
        ["0", "not_attempted"],
    )
    if rows["measurement_distance_reject_plane"][0][1] != "1":
        raise ValueError("distance rejection case did not fit a valid plane")
    if rows["measurement_plane_reject_plane"][0][1] != "0":
        raise ValueError("plane rejection case did not reject plane fitting")
    weight_row = rows["measurement_weight_reject_plane"][0]
    if weight_row[1] != "1" or float(weight_row[-1]) > 0.9:
        raise ValueError("weight rejection case did not cross its threshold")

    d3_rows = load_rows(data_directory / "d3_contract_expected.tsv")
    success_stages = [
        fields[-1] for fields in d3_rows["d3_success_atomic"]
        if fields[0] == "core_stage"
    ]
    if success_stages != [
        "pre_update_state_captured",
        "iekf_measurement_diagnostics_captured",
        "post_update_state_and_current_covariance_captured",
        "map_commit_succeeded",
        "success_output_eligible",
    ]:
        raise ValueError("D3-5/D3-9 core success order changed")


def validate_full_oracle(data_directory: Path) -> None:
    """Require complete x/P, h/h_x, metadata, and covariance records."""

    sections = load_sections(
        data_directory / "legacy_equivalence_expected.tsv"
    )
    for case_id in (
        "iekf_single_call",
        "iekf_converged",
        "iekf_max_iterations",
        "iekf_no_effective",
    ):
        require_count(sections, f"{case_id}_before_covariance", 529)
        require_count(sections, f"{case_id}_after_covariance", 529)
        for timing in ("before", "after"):
            state_count = sum(
                count
                for section, count in sections.items()
                if section.startswith(f"{case_id}_{timing}_state_")
            )
            if state_count != 36:
                raise ValueError(
                    f"{case_id}_{timing}_state: count {state_count} != 36"
                )
    if any(section.startswith("d3_") for section in sections):
        raise ValueError("D3-only numeric rows leaked into legacy expected")
    d3_sections = load_sections(data_directory / "d3_contract_expected.tsv")
    for case_id in (
        "iekf_single_call",
        "iekf_converged",
        "iekf_max_iterations",
    ):
        require_count(
            d3_sections,
            f"d3_current_covariance_{case_id}",
            36,
        )
    for case_id in (
        "measurement_valid_extrinsic_on",
        "measurement_valid_extrinsic_off",
    ):
        require_count(sections, f"{case_id}_h", 3)
        require_count(sections, f"{case_id}_hx", 36)
        require_count(sections, f"{case_id}_effective", 3)
        require_count(sections, f"{case_id}_normal", 3)
    for case_id in (
        "downsample_below_five",
        "downsample_equal_five",
        "downsample_ordinary",
        "downsample_near_capacity",
    ):
        require_count(sections, f"{case_id}_metadata", 1)


def parse_arguments() -> argparse.Namespace:
    """Parse an optional fixture directory for tracked or regenerated data."""

    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--data-dir",
        type=Path,
        default=REPOSITORY_ROOT / "test/data/mapping_engine",
    )
    return parser.parse_args()


def main() -> int:
    """Run complete V2 and reference-side V3 fixture validation."""

    data_directory = parse_arguments().data_dir.resolve()
    checksums = parse_checksums(data_directory)
    manifest = json.loads(
        (data_directory / "case_manifest.json").read_text(encoding="utf-8")
    )
    if manifest["schema_version"] != 1:
        raise ValueError("unexpected mapping fixture schema")
    if manifest["planning_baseline"] != BASELINE:
        raise ValueError("unexpected mapping planning baseline")
    if manifest["fixture_format"]["sha256_excludes"] != ["SHA256SUMS"]:
        raise ValueError("SHA256SUMS exclusion contract changed")
    validate_tolerances(manifest)
    validate_cases(manifest, data_directory)
    validate_branch_hits(data_directory)
    validate_full_oracle(data_directory)
    print(
        "mapping fixtures passed: "
        f"{len(manifest['cases'])} cases, {len(checksums)} hashed files"
    )
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        print(f"mapping fixture validation failed: {error}", file=sys.stderr)
        sys.exit(1)
