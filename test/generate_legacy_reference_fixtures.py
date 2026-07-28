#!/usr/bin/env python3
"""Generate and verify task-1.3 sensor-frontend reference fixtures.

Public interface:
  --mode update writes canonical expected files and SHA256SUMS.
  --mode verify regenerates three independent copies and compares them.
  --manifest and --runner identify the canonical case manifest and the
  test-only C++ legacy runner.

The script runs only cases marked ``legacy_equivalence`` through the old ROS 1
frontend and ImuProcess. Cases marked ``d2_contract_only`` are copied from the
confirmed manifest into a deterministic expected table and are never sent to
the legacy runner. This module is test infrastructure: production targets must
not import, install, or invoke it.
"""

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
from typing import Any, Dict, List, Optional, Set

from d2_contract_schema import (
    D2_CONTRACT_CASE_IDS,
    D2ContractSchemaError,
    validate_case as validate_d2_contract_case,
)
from legacy_reference_fixture_validation import (
    LegacyOutputValidationError,
    validate_legacy_outputs,
)


REPOSITORY = Path(__file__).resolve().parents[1]
SCHEMA_VERSION = 1
ORACLE_KINDS = {"legacy_equivalence", "d2_contract_only"}
LEGACY_CASE_IDS = (
    "legacy_stationary_initialization",
    "legacy_motion_nonidentity_extrinsic",
)
MANIFEST_FIELDS = {
    "schema_version",
    "legacy_source",
    "fixture_format",
    "comparison_tolerances",
    "capacity_defaults",
    "max_raw_imu_interval_seconds",
    "d2_expected_file",
    "cases",
}
SOURCE_COMMIT = "30bb2fc16b3a0c13863c35e561ddcaaa32b67a84"
STABILIZED_SOURCE_PATH = "src/IMU_Processing.hpp"
BASELINE_SOURCE_SHA256 = (
    "798c57447f296ab3b366d8f458c5a13cc567e91cbba89ac3b53d9b4bcc22a27f"
)
SOURCE_SHA256 = (
    "8010c6c92dbfb4c4db80e5d533ffb7232d8454c26e8287aa24037f25edac7727"
)
PATCH_SHA256 = (
    "86e4b700fb4a83b9b8a8ad0c4b7f9c6a96439dc092b757ad4c1b7d7b3d161c8f"
)
D2_EXPECTED_COLUMNS = (
    "case_id",
    "decision_ids",
    "assertion_index",
    "key",
    "value_json",
)
NONFINITE_FIELD = re.compile(
    rb"(^|,)[+-]?(?:nan|inf(?:inity)?)(?=,|\r?$)", re.IGNORECASE | re.MULTILINE
)


class FixtureError(RuntimeError):
    """Reports a malformed manifest, unstable fixture, or failed legacy run."""


def require(condition: bool, message: str) -> None:
    """Raise FixtureError when one fixture contract is not satisfied."""
    if not condition:
        raise FixtureError(message)


def relative_path(data_directory: Path, value: str, label: str) -> Path:
    """Resolve one manifest path while rejecting absolute and parent paths."""
    candidate = Path(value)
    require(not candidate.is_absolute(), f"{label} must be relative: {value}")
    require(".." not in candidate.parts, f"{label} contains '..': {value}")
    require(candidate.parts, f"{label} must not be empty")
    return data_directory / candidate


def unique_json_object(pairs: List[Any]) -> Dict[str, Any]:
    """Build one JSON object while rejecting duplicate member names."""
    result: Dict[str, Any] = {}
    for key, value in pairs:
        require(key not in result, f"duplicate JSON key: {key}")
        result[key] = value
    return result


def reject_nonfinite_json(token: str) -> None:
    """Reject JSON NaN and Infinity extensions before fixture validation."""
    raise FixtureError(f"non-finite JSON number is forbidden: {token}")


def read_utf8_lf(path: Path, label: str) -> str:
    """Read one text artifact after enforcing UTF-8, LF, and final newline."""
    try:
        data = path.read_bytes()
    except OSError as error:
        raise FixtureError(f"cannot read {label} {path}: {error}") from error
    require(b"\r" not in data, f"{label} must use LF line endings")
    require(data.endswith(b"\n"), f"{label} must end with one LF")
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError as error:
        raise FixtureError(f"{label} must be UTF-8: {path}") from error


def load_manifest(path: Path) -> Dict[str, Any]:
    """Load the UTF-8 JSON case manifest and require a mapping root."""
    try:
        manifest = json.loads(
            read_utf8_lf(path, "manifest"),
            object_pairs_hook=unique_json_object,
            parse_constant=reject_nonfinite_json,
        )
    except (OSError, json.JSONDecodeError) as error:
        raise FixtureError(f"cannot read manifest {path}: {error}") from error
    require(type(manifest) is dict, "manifest root must be an object")
    return manifest


def validate_source_identity(manifest: Dict[str, Any]) -> None:
    """Require the reviewed task-1.2 legacy source and patch identities."""
    source = manifest.get("legacy_source")
    require(type(source) is dict, "legacy_source must be an object")
    expected = {
        "phase2_start_commit": SOURCE_COMMIT,
        "baseline_source_sha256": BASELINE_SOURCE_SHA256,
        "stabilized_source_sha256": SOURCE_SHA256,
        "stabilization_patch_sha256": PATCH_SHA256,
        "source_mode": "100644",
    }
    require(source == expected, "legacy_source identity differs")


def verify_legacy_source_tree() -> None:
    """Require the exact reviewed production tree before invoking the oracle."""
    protected_paths = ("src", "include", "launch", "config", "package.xml", "msg")
    unchanged = subprocess.run(
        [
            "git", "diff", "--quiet", SOURCE_COMMIT, "--",
            *protected_paths, f":(exclude){STABILIZED_SOURCE_PATH}",
        ],
        cwd=REPOSITORY,
        check=False,
    )
    require(unchanged.returncode == 0,
            "legacy production tree has a non-D2-6 difference")
    untracked = subprocess.run(
        [
            "git", "ls-files", "--others", "--exclude-standard", "--",
            *protected_paths,
        ],
        cwd=REPOSITORY,
        check=True,
        capture_output=True,
        text=True,
    )
    require(not untracked.stdout.strip(),
            "legacy production tree contains untracked files")
    baseline = subprocess.run(
        ["git", "show", f"{SOURCE_COMMIT}:{STABILIZED_SOURCE_PATH}"],
        cwd=REPOSITORY,
        check=True,
        capture_output=True,
    ).stdout
    require(sha256_bytes(baseline) == BASELINE_SOURCE_SHA256,
            "legacy baseline source identity differs")
    stabilized = REPOSITORY / STABILIZED_SOURCE_PATH
    require(stabilized.is_file(), "stabilized legacy source is missing")
    require(sha256(stabilized) == SOURCE_SHA256,
            "stabilized legacy source identity differs")
    patch = subprocess.run(
        [
            "git", "--no-pager", "diff", "--no-ext-diff", "--no-textconv",
            "--no-color", "--binary", "--full-index", "--src-prefix=a/",
            "--dst-prefix=b/", SOURCE_COMMIT, "--", STABILIZED_SOURCE_PATH,
        ],
        cwd=REPOSITORY,
        check=True,
        capture_output=True,
    ).stdout
    require(sha256_bytes(patch) == PATCH_SHA256,
            "legacy stabilization patch identity differs")
    index_entry = subprocess.run(
        ["git", "ls-files", "--stage", "--", STABILIZED_SOURCE_PATH],
        cwd=REPOSITORY,
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    require(index_entry.startswith("100644 "),
            "stabilized legacy source mode differs")


def validate_format_contract(manifest: Dict[str, Any]) -> None:
    """Check deterministic encoding, numeric precision, and comparison limits."""
    fixture_format = manifest.get("fixture_format")
    require(type(fixture_format) is dict, "fixture_format must be an object")
    expected_format = {
        "encoding": "UTF-8",
        "line_endings": "LF",
        "locale": "C",
        "float_precision": "max_digits10",
    }
    require(fixture_format == expected_format, "fixture_format differs")
    tolerances = manifest.get("comparison_tolerances")
    require(type(tolerances) is dict, "comparison_tolerances must be an object")
    expected_tolerances = {
        "group_time_and_imu_absolute": 1e-12,
        "ekf_absolute": 1e-9,
        "point_absolute": 1e-6,
    }
    require(
        all(type(value) is float for value in tolerances.values())
        and tolerances == expected_tolerances,
        "comparison tolerances differ",
    )


def validate_capacity_contract(manifest: Dict[str, Any]) -> None:
    """Require all four user-confirmed D2-1 capacity values and count scopes."""
    capacity = manifest.get("capacity_defaults")
    require(type(capacity) is dict, "capacity_defaults must be an object")
    expected_capacity = {
        "lidar_frames_including_pending": 20,
        "points_per_frame": 80000,
        "points_including_pending": 400000,
        "imu_samples": 1000,
        "ros_parameters_added": False,
    }
    require(
        all(
            type(capacity.get(key)) is int
            for key in (
                "lidar_frames_including_pending",
                "points_per_frame",
                "points_including_pending",
                "imu_samples",
            )
        )
        and type(capacity.get("ros_parameters_added")) is bool
        and capacity == expected_capacity,
        "capacity_defaults differ from D2-1",
    )


def validate_case_common(case: Dict[str, Any], seen: Set[str]) -> str:
    """Validate common case identity fields and return the unique case id."""
    require(type(case) is dict, "each case must be an object")
    case_id = case.get("id")
    require(type(case_id) is str and bool(case_id), "case id must be non-empty")
    require(case_id not in seen, f"duplicate case id: {case_id}")
    require(re.fullmatch(r"[a-z0-9_]+", case_id) is not None,
            f"case id is not filesystem-safe: {case_id}")
    seen.add(case_id)
    require(case.get("oracle_kind") in ORACLE_KINDS,
            f"{case_id}: unsupported oracle_kind")
    decisions = case.get("decision_ids")
    require(type(decisions) is list and bool(decisions),
            f"{case_id}: decision_ids must be a non-empty list")
    require(all(type(item) is str and item.startswith("D2-")
                for item in decisions),
            f"{case_id}: invalid decision id")
    require(len(decisions) == len(set(decisions)),
            f"{case_id}: duplicate decision id")
    require(set(decisions) <= {f"D2-{index}" for index in range(1, 10)},
            f"{case_id}: decision id is outside D2-1 through D2-9")
    return case_id


def validate_legacy_case(
    case: Dict[str, Any],
    data_directory: Path,
) -> None:
    """Validate one legacy case without interpreting its runner protocol."""
    case_id = case["id"]
    require(set(case) == {
        "id",
        "oracle_kind",
        "decision_ids",
        "legacy_driver",
        "input_file",
        "expected_files",
    }, f"{case_id}: legacy case fields differ")
    input_path = relative_path(
        data_directory, case.get("input_file", ""), f"{case_id} input_file")
    require(input_path.is_file(), f"{case_id}: missing input file {input_path}")
    read_utf8_lf(input_path, f"{case_id} input")
    expected = case.get("expected_files")
    require(type(expected) is list and bool(expected),
            f"{case_id}: expected_files must be a non-empty list")
    require(len(expected) == len(set(expected)),
            f"{case_id}: duplicate expected file")
    for value in expected:
        require(type(value) is str, f"{case_id}: expected path is not a string")
        relative_path(data_directory, value, f"{case_id} expected file")
        require(Path(value).name.startswith(case_id + "_"),
                f"{case_id}: expected filename lacks case prefix")
    require(case.get("legacy_driver") == "real_ros1_frontend_and_imu_process",
            f"{case_id}: legacy driver differs")


def validate_d2_case(case: Dict[str, Any]) -> None:
    """Validate one contract-only case and its typed expected assertions."""
    case_id = case["id"]
    require("input_file" not in case, f"{case_id}: D2 case has legacy input")
    require("legacy_driver" not in case, f"{case_id}: D2 case has legacy driver")
    initial = case.get("initial_state")
    events = case.get("events")
    assertions = case.get("expected_assertions")
    require(type(initial) is dict and bool(initial),
            f"{case_id}: initial_state must be a non-empty object")
    require(type(events) is list and bool(events),
            f"{case_id}: events must be a non-empty list")
    require(type(assertions) is list and bool(assertions),
            f"{case_id}: expected_assertions must be non-empty")
    for assertion in assertions:
        require(type(assertion) is dict and set(assertion) == {"key", "value"},
                f"{case_id}: malformed expected assertion")
        require(type(assertion["key"]) is str and bool(assertion["key"]),
                f"{case_id}: empty assertion key")
    try:
        validate_d2_contract_case(case)
    except D2ContractSchemaError as error:
        raise FixtureError(f"{case_id}: {error}") from error


def validate_manifest(manifest: Dict[str, Any], data_directory: Path) -> None:
    """Validate the complete case inventory and cross-case fixture contract."""
    require(set(manifest) == MANIFEST_FIELDS, "manifest fields differ")
    require(
        type(manifest.get("schema_version")) is int
        and manifest["schema_version"] == SCHEMA_VERSION,
            "schema_version must be integer 1")
    validate_source_identity(manifest)
    validate_format_contract(manifest)
    validate_capacity_contract(manifest)
    require(
        type(manifest.get("max_raw_imu_interval_seconds")) is float
        and manifest["max_raw_imu_interval_seconds"] == 0.020001,
            "maximum raw IMU interval differs")
    require(
        type(manifest.get("d2_expected_file")) is str
        and manifest["d2_expected_file"] == "d2_contract_expected.csv",
            "D2 expected filename differs")
    cases = manifest.get("cases")
    require(type(cases) is list and bool(cases), "cases must be non-empty")
    seen: Set[str] = set()
    case_inventory = []
    for case in cases:
        case_id = validate_case_common(case, seen)
        case_inventory.append((case["oracle_kind"], case_id))
        if case["oracle_kind"] == "legacy_equivalence":
            validate_legacy_case(case, data_directory)
            continue
        validate_d2_case(case)
    expected_inventory = tuple(
        ("legacy_equivalence", case_id)
        for case_id in LEGACY_CASE_IDS
    ) + tuple(
        ("d2_contract_only", case_id)
        for case_id in D2_CONTRACT_CASE_IDS
    )
    require(
        tuple(case_inventory) == expected_inventory,
        "case inventory, kind, or order differs",
    )


def legacy_cases(manifest: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Return legacy cases in canonical manifest order."""
    return [
        case for case in manifest["cases"]
        if case["oracle_kind"] == "legacy_equivalence"
    ]


def d2_cases(manifest: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Return D2-only cases in canonical manifest order."""
    return [
        case for case in manifest["cases"]
        if case["oracle_kind"] == "d2_contract_only"
    ]


def write_d2_expected(manifest: Dict[str, Any], output: Path) -> None:
    """Write confirmed D2 assertions without invoking any legacy executable."""
    with output.open("w", encoding="utf-8", newline="\n") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(D2_EXPECTED_COLUMNS)
        for case in d2_cases(manifest):
            decisions = ";".join(case["decision_ids"])
            for index, assertion in enumerate(case["expected_assertions"]):
                value = json.dumps(
                    assertion["value"],
                    allow_nan=False,
                    ensure_ascii=False,
                    sort_keys=True,
                    separators=(",", ":"),
                )
                writer.writerow(
                    [case["id"], decisions, index, assertion["key"], value])


def runner_environment() -> Dict[str, str]:
    """Return a deterministic single-threaded environment for legacy math."""
    environment = os.environ.copy()
    environment.update({
        "LC_ALL": "C",
        "LANG": "C",
        "OMP_NUM_THREADS": "1",
        "OPENBLAS_NUM_THREADS": "1",
        "MKL_NUM_THREADS": "1",
    })
    return environment


def invoke_runner(
    runner: Path,
    input_path: Path,
    output_directory: Path,
    memcheck_log: Optional[Path] = None,
) -> None:
    """Run one fresh legacy process, optionally under strict Memcheck."""
    command: List[str] = [str(runner), str(input_path), str(output_directory)]
    if memcheck_log is not None:
        command = [
            "valgrind",
            "--quiet",
            "--tool=memcheck",
            "--track-origins=yes",
            "--leak-check=full",
            "--show-leak-kinds=definite",
            "--errors-for-leak-kinds=definite",
            "--error-exitcode=86",
            f"--log-file={memcheck_log}",
            *command,
        ]
    result = subprocess.run(
        command,
        check=False,
        capture_output=True,
        env=runner_environment(),
        text=True,
    )
    if result.returncode != 0:
        diagnostics = ""
        if memcheck_log is not None and memcheck_log.exists():
            diagnostics = memcheck_log.read_text(encoding="utf-8")
        raise FixtureError(
            f"legacy runner failed ({result.returncode}) for {input_path.name}\n"
            f"{result.stdout}{result.stderr}{diagnostics}")
    if memcheck_log is not None:
        require(not memcheck_log.read_bytes(),
                f"Memcheck emitted diagnostics for {input_path.name}")


def expected_output_names(manifest: Dict[str, Any]) -> Set[str]:
    """Return the exact generated expected-file inventory."""
    names = {manifest["d2_expected_file"]}
    for case in legacy_cases(manifest):
        names.update(case["expected_files"])
    return names


def generate_once(
    manifest: Dict[str, Any],
    data_directory: Path,
    runner: Path,
    output_directory: Path,
    use_memcheck: bool = False,
) -> None:
    """Generate every expected file once using one process per legacy case."""
    output_directory.mkdir(parents=True, exist_ok=False)
    for index, case in enumerate(legacy_cases(manifest)):
        input_path = relative_path(
            data_directory, case["input_file"], f"{case['id']} input")
        log = output_directory / f".memcheck-{index}.log"
        invoke_runner(
            runner,
            input_path,
            output_directory,
            log if use_memcheck else None,
        )
        try:
            validate_legacy_outputs(case, input_path, output_directory)
        except LegacyOutputValidationError as error:
            raise FixtureError(
                f"{case['id']}: generated output is incomplete: {error}"
            ) from error
        if use_memcheck:
            log.unlink()
    write_d2_expected(
        manifest, output_directory / manifest["d2_expected_file"])
    actual = {
        path.name for path in output_directory.iterdir() if path.is_file()
    }
    require(actual == expected_output_names(manifest),
            f"generated file inventory differs: {sorted(actual)}")


def compare_directories(left: Path, right: Path) -> None:
    """Require identical filenames and bytes in two generated directories."""
    left_files = sorted(path.name for path in left.iterdir() if path.is_file())
    right_files = sorted(path.name for path in right.iterdir() if path.is_file())
    require(left_files == right_files, "generated filename sets differ")
    for name in left_files:
        require((left / name).read_bytes() == (right / name).read_bytes(),
                f"generated bytes differ for {name}")


def require_finite_legacy_outputs(
    manifest: Dict[str, Any],
    output_directory: Path,
) -> None:
    """Reject textual NaN or Inf fields in every legacy numeric expected CSV."""
    for case in legacy_cases(manifest):
        for name in case["expected_files"]:
            data = (output_directory / name).read_bytes()
            require(NONFINITE_FIELD.search(data) is None,
                    f"non-finite numeric field in {name}")
            require(b"\r" not in data, f"non-LF line ending in {name}")


def generate_three(
    manifest: Dict[str, Any],
    data_directory: Path,
    runner: Path,
    root: Path,
) -> Path:
    """Generate three independent runs and return the first stable directory."""
    runs = [root / f"run-{index}" for index in range(1, 4)]
    for run in runs:
        generate_once(manifest, data_directory, runner, run)
        require_finite_legacy_outputs(manifest, run)
    compare_directories(runs[0], runs[1])
    compare_directories(runs[0], runs[2])
    return runs[0]


def hashed_artifact_names(
    manifest_path: Path,
    manifest: Dict[str, Any],
) -> List[str]:
    """Return sorted input, manifest, interface, and expected artifact paths."""
    names = {
        manifest_path.name,
        "ros1_interface_manifest.json",
        *expected_output_names(manifest),
    }
    names.update(case["input_file"] for case in legacy_cases(manifest))
    return sorted(names)


def sha256(path: Path) -> str:
    """Return the lowercase SHA-256 digest of one fixture artifact."""
    return sha256_bytes(path.read_bytes())


def sha256_bytes(data: bytes) -> str:
    """Return the lowercase SHA-256 digest of an in-memory byte sequence."""
    return hashlib.sha256(data).hexdigest()


def write_hashes(
    manifest_path: Path,
    manifest: Dict[str, Any],
    data_directory: Path,
) -> None:
    """Write the canonical relative-path SHA256SUMS file."""
    names = hashed_artifact_names(manifest_path, manifest)
    lines = []
    for name in names:
        path = relative_path(data_directory, name, "hashed artifact")
        require(path.is_file(), f"missing hashed artifact: {name}")
        lines.append(f"{sha256(path)}  {name}\n")
    (data_directory / "SHA256SUMS").write_text(
        "".join(lines), encoding="utf-8", newline="\n")


def verify_hashes(
    manifest_path: Path,
    manifest: Dict[str, Any],
    data_directory: Path,
) -> None:
    """Verify exact, unique, relative SHA entries and every artifact digest."""
    hash_path = data_directory / "SHA256SUMS"
    require(hash_path.is_file(), "SHA256SUMS is missing")
    hash_bytes = hash_path.read_bytes()
    require(b"\r" not in hash_bytes, "SHA256SUMS must use LF line endings")
    require(hash_bytes.endswith(b"\n"),
            "SHA256SUMS must end with one LF")
    records: Dict[str, str] = {}
    record_order: List[str] = []
    for line in hash_bytes.decode("utf-8").splitlines():
        parts = line.split("  ", 1)
        require(len(parts) == 2 and re.fullmatch(r"[0-9a-f]{64}", parts[0]),
                f"malformed SHA256SUMS line: {line}")
        require(parts[1] not in records, f"duplicate hash path: {parts[1]}")
        records[parts[1]] = parts[0]
        record_order.append(parts[1])
    expected = hashed_artifact_names(manifest_path, manifest)
    require(record_order == expected,
            "SHA256SUMS paths are missing, extra, or not sorted")
    for name in expected:
        path = relative_path(data_directory, name, "SHA256SUMS path")
        require(path.is_file(), f"hashed artifact is missing: {name}")
        read_utf8_lf(path, f"hashed artifact {name}")
        require(sha256(path) == records[name], f"SHA-256 differs for {name}")


def update_canonical(
    manifest_path: Path,
    manifest: Dict[str, Any],
    runner: Path,
) -> None:
    """Regenerate stable canonical expected files and their hashes."""
    data_directory = manifest_path.parent
    with tempfile.TemporaryDirectory(prefix="fast-lio-reference-update-") as temp:
        stable = generate_three(
            manifest, data_directory, runner, Path(temp))
        for name in expected_output_names(manifest):
            shutil.copyfile(stable / name, data_directory / name)
    write_hashes(manifest_path, manifest, data_directory)


def verify_canonical(
    manifest_path: Path,
    manifest: Dict[str, Any],
    runner: Path,
    use_memcheck: bool,
) -> None:
    """Regenerate three times, compare canonical bytes, hashes, and Memcheck."""
    data_directory = manifest_path.parent
    with tempfile.TemporaryDirectory(prefix="fast-lio-reference-verify-") as temp:
        temp_root = Path(temp)
        stable = generate_three(manifest, data_directory, runner, temp_root)
        for name in expected_output_names(manifest):
            require(
                (stable / name).read_bytes() == (data_directory / name).read_bytes(),
                f"canonical expected differs for {name}",
            )
        if use_memcheck:
            checked = temp_root / "memcheck"
            generate_once(
                manifest,
                data_directory,
                runner,
                checked,
                use_memcheck=True,
            )
            compare_directories(stable, checked)
    verify_hashes(manifest_path, manifest, data_directory)


def parse_arguments() -> argparse.Namespace:
    """Parse the explicit update/verify command-line contract."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", required=True, choices=("update", "verify"))
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--runner", required=True, type=Path)
    parser.add_argument("--memcheck", action="store_true")
    return parser.parse_args()


def main() -> int:
    """Validate inputs, execute the requested fixture action, and report it."""
    arguments = parse_arguments()
    manifest_path = arguments.manifest.resolve()
    runner = arguments.runner.resolve()
    require(manifest_path.is_file(), f"manifest is missing: {manifest_path}")
    require(runner.is_file() and os.access(runner, os.X_OK),
            f"runner is not executable: {runner}")
    require(not arguments.memcheck or arguments.mode == "verify",
            "--memcheck is only valid with --mode verify")
    manifest = load_manifest(manifest_path)
    validate_manifest(manifest, manifest_path.parent)
    verify_legacy_source_tree()
    if arguments.mode == "update":
        update_canonical(manifest_path, manifest, runner)
        print("[PASS] updated legacy reference fixtures after 3 identical runs")
        return 0
    verify_canonical(
        manifest_path, manifest, runner, arguments.memcheck)
    suffix = " with Memcheck" if arguments.memcheck else ""
    print(f"[PASS] legacy reference fixtures verified{suffix}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except FixtureError as error:
        print(f"legacy reference fixture failure: {error}", file=os.sys.stderr)
        raise SystemExit(1)
