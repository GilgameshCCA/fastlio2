#!/usr/bin/env python3
"""Verify Phase 4 reference files and replay existing synchronous oracles."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from typing import Dict, List, Tuple


def sha256(path: Path) -> str:
    """Return the lowercase SHA-256 digest for one file."""
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_json(path: Path) -> dict:
    """Load one UTF-8 JSON object."""
    with path.open(encoding="utf-8") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise ValueError(f"{path}: root must be an object")
    return value


def read_sha_manifest(path: Path) -> Dict[str, str]:
    """Parse a sha256sum-compatible manifest without accepting duplicate names."""
    entries: Dict[str, str] = {}
    for line_number, line in enumerate(
            path.read_text(encoding="utf-8").splitlines(), 1):
        digest, separator, name = line.partition("  ")
        if separator != "  " or len(digest) != 64 or not name:
            raise ValueError(f"{path}:{line_number}: malformed SHA entry")
        if name in entries:
            raise ValueError(f"{path}:{line_number}: duplicate {name}")
        entries[name] = digest
    return entries


def verify_sha_directory(directory: Path) -> None:
    """Verify an exact directory manifest that excludes only SHA256SUMS itself."""
    manifest_path = directory / "SHA256SUMS"
    entries = read_sha_manifest(manifest_path)
    actual_names = {
        path.name
        for path in directory.iterdir()
        if path.is_file() and path.name != "SHA256SUMS"
    }
    if set(entries) != actual_names:
        raise ValueError(
            f"{manifest_path}: files differ: "
            f"manifest={sorted(entries)} actual={sorted(actual_names)}")
    for name, expected in entries.items():
        actual = sha256(directory / name)
        if actual != expected:
            raise ValueError(
                f"{directory / name}: {actual} != {expected}")


def verify_sync_value_map(repo: Path, fixture: Path) -> None:
    """Ensure every Phase 4 value category selects a real upstream oracle row."""
    expected_categories = {
        "frontend_state",
        "frontend_covariance",
        "frontend_point_fields",
        "frontend_cloud_metadata",
        "mapping_state",
        "mapping_covariance",
        "mapping_statistics_and_order",
        "mapping_point_fields",
        "mapping_cloud_metadata",
    }
    map_path = fixture / "sync_reference_expected.tsv"
    with map_path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    categories = {row["category"] for row in rows}
    if categories != expected_categories:
        raise ValueError(f"{map_path}: incomplete value categories")
    for row in rows:
        source = repo / row["source_file"]
        selector = row["required_selector"]
        if not source.is_file():
            raise ValueError(f"{map_path}: missing {source}")
        if not any(
                line.startswith(selector)
                for line in source.read_text(
                    encoding="utf-8").splitlines()):
            raise ValueError(
                f"{map_path}: selector {selector!r} missing in {source}")


def verify_event_matrix(manifest: dict, fixture: Path) -> None:
    """Validate the closed event set, ordering, reasons, masks, and Q+2 plan."""
    expected_events = {
        "SessionStarted",
        "SessionInterrupted",
        "ImuInitializationCompleted",
        "TerminalFault",
    }
    if set(manifest["event_types"]) != expected_events:
        raise ValueError("event_types is not the D4-9 closed set")
    if manifest["expected_files"] != {
            "synchronous_value_map": "sync_reference_expected.tsv",
            "session_and_event_sequences": "session_event_expected.tsv",
    }:
        raise ValueError("expected file names changed")
    if (set(manifest["pre_anchor_no_increment_reasons"]) !=
            set(manifest["post_anchor_session_reasons"])):
        raise ValueError("pre/post-anchor discontinuity reasons differ")

    event_path = fixture / "session_event_expected.tsv"
    with event_path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    by_case: Dict[str, List[Dict[str, str]]] = {}
    for row in rows:
        if row["event"] not in expected_events:
            raise ValueError(f"{event_path}: unknown event {row['event']}")
        by_case.setdefault(row["case"], []).append(row)
    for case, events in by_case.items():
        actual = [int(row["sequence"]) for row in events]
        if actual != list(range(len(events))):
            raise ValueError(f"{event_path}: non-contiguous order for {case}")

    required_cases = set(manifest["normal_cases"])
    required_cases.add("pre_anchor_all_discontinuities")
    required_cases.update(
        f"post_anchor_{reason}"
        for reason in manifest["post_anchor_session_reasons"])
    required_cases.update(
        f"terminal_{reason}"
        for reason in manifest["terminal_fault_reasons"])
    required_cases.update(manifest["callback_failure_cases"])
    required_cases.update({
        "output_product_bitmasks_0_to_31",
        "queue_pressure_q4_pool6",
    })
    if set(by_case) != required_cases:
        raise ValueError(f"{event_path}: case matrix is incomplete")

    def signature(case: str) -> List[Tuple[str, str, str, str, str]]:
        """Return fields that define one event sequence contract."""
        return [
            (
                row["event"],
                row["session_id"],
                row["old_session_id"],
                row["new_session_id"],
                row["reason"],
            )
            for row in by_case[case]
        ]

    started = ("SessionStarted", "1", "-", "-", "-")
    initialized = (
        "ImuInitializationCompleted", "1", "-", "-", "-")
    for case in manifest["normal_cases"]:
        if signature(case) != [started, initialized]:
            raise ValueError(f"{event_path}: invalid normal sequence {case}")
    if signature("pre_anchor_all_discontinuities") != [started]:
        raise ValueError(f"{event_path}: pre-anchor sequence increments ID")

    for reason in manifest["post_anchor_session_reasons"]:
        case = f"post_anchor_{reason}"
        expected = [
            started,
            ("SessionInterrupted", "-", "1", "2", reason),
            ("SessionStarted", "2", "-", "-", "-"),
            ("ImuInitializationCompleted", "2", "-", "-", "-"),
        ]
        if signature(case) != expected:
            raise ValueError(f"{event_path}: invalid transition {case}")
    for reason in manifest["terminal_fault_reasons"]:
        case = f"terminal_{reason}"
        expected = [
            started,
            ("TerminalFault", "1", "-", "-", reason),
        ]
        if signature(case) != expected:
            raise ValueError(f"{event_path}: invalid terminal case {case}")
    if signature("result_callback_exception") != [
            started,
            initialized,
            (
                "TerminalFault",
                "1",
                "-",
                "-",
                "result_callback_exception",
            ),
    ]:
        raise ValueError(f"{event_path}: invalid result callback failure")
    if signature("event_callback_exception") != [started]:
        raise ValueError(f"{event_path}: event failure recurses")
    if manifest["callback_failure_cases"] != {
            "result_callback_exception": {
                "terminal_fault_attempts": 1,
                "event_delivery_failed": False,
            },
            "event_callback_exception": {
                "terminal_fault_attempts": 0,
                "event_delivery_failed": True,
            },
    }:
        raise ValueError("callback failure contract changed")
    for case in (
            "output_product_bitmasks_0_to_31",
            "queue_pressure_q4_pool6"):
        if signature(case) != [started, initialized]:
            raise ValueError(f"{event_path}: invalid non-session case {case}")

    products = manifest["output_products"]
    if products["default_mask"] != 0:
        raise ValueError("all point products must default disabled")
    if products["tested_bitmasks"] != list(range(32)):
        raise ValueError("all five-product bitmasks must be planned")
    if products["point_fields"] != [
            "x", "y", "z", "intensity",
            "normal_x", "normal_y", "normal_z", "curvature"]:
        raise ValueError("point field contract changed")
    pressure = manifest["queue_pressure"]
    if pressure["pool_slots"] != pressure["declared_queue_capacity"] + 2:
        raise ValueError("result pool is not exactly Q+2")
    maximum = pressure["maximum_normal_in_flight"]
    if sum(maximum.values()) != pressure["pool_slots"]:
        raise ValueError("normal in-flight ownership does not fill Q+2")


def replay_oracles(
        manifest: dict, repo: Path, build_dir: Path, repetitions: int) -> None:
    """Run each existing fixture-backed synchronous executable repeatedly."""
    for replay in manifest["synchronous_replays"]:
        binary = build_dir / replay["binary"]
        if not binary.is_file():
            raise ValueError(f"missing replay binary: {binary}")
        for repetition in range(1, repetitions + 1):
            completed = subprocess.run(
                [str(binary)],
                cwd=repo / replay["working_directory"],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                universal_newlines=True,
                check=False,
            )
            output = completed.stdout
            if completed.returncode != 0:
                raise RuntimeError(
                    f"{binary.name} replay {repetition} failed:\n{output}")
            if replay["success_marker"] not in output:
                raise RuntimeError(
                    f"{binary.name} replay {repetition} missed marker")


def main() -> int:
    """Parse CLI arguments, verify immutable references, and replay them."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", required=True, type=Path)
    parser.add_argument("--repetitions", type=int, default=3)
    args = parser.parse_args()
    if args.repetitions < 1:
        parser.error("--repetitions must be positive")

    repo = Path(__file__).resolve().parents[1]
    fixture = repo / "test/data/fast_lio_core"
    manifest = read_json(fixture / "case_manifest.json")
    verify_sha_directory(fixture)
    for upstream in manifest["upstream_fixtures"]:
        directory = repo / upstream["directory"]
        sums = directory / "SHA256SUMS"
        if sha256(sums) != upstream["sha256sums_sha256"]:
            raise ValueError(f"{sums}: pinned manifest digest changed")
        verify_sha_directory(directory)
    verify_sync_value_map(repo, fixture)
    verify_event_matrix(manifest, fixture)
    replay_oracles(
        manifest, repo, args.build_dir.resolve(), args.repetitions)
    print(
        f"phase4 synchronous reference passed "
        f"({args.repetitions} repetitions)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, RuntimeError) as error:
        print(f"phase4 synchronous reference failed: {error}", file=sys.stderr)
        sys.exit(1)
