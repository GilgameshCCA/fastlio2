#!/usr/bin/env python3
"""Validate the immutable phase-six memory scenario data contract.

Interface: pass ``--source-dir`` for the repository root. The test validates
the phase-six schemas, exact case list, expected coverage, suppression
fingerprints, and all referenced SHA manifests without executing production
code. Example: ``phase6_memory_data_test.py --source-dir .``.

Boundary: this module reads fixture text only. It must not open the protected
bag database, derive machine RSS goldens, edit manifests, or weaken production
tests into data-only checks.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path


CASE_FIELDS = {
    "id", "scope", "driver", "seed", "warmup_units", "evaluation_units",
    "repetitions", "driver_phases", "covers", "expected_case",
}
CASE_IDS = [
    "sync_rebuild", "async_rebuild_pressure", "stationary_dense",
    "bounded_loop", "open_space", "multi_axis_move", "rebuild_active",
    "logger_capacity", "map_capacity_atomic", "map_capacity_partial",
    "session_same_id", "session_incrementing_id", "stop_crossing",
    "ros2_no_input", "ros2_stable", "ros2_output_enabled", "ros2_map_move",
    "ros2_session_replace", "ros2_fault_stop", "real_mid360",
]
EXPECTED_HEADER = [
    "case_id", "observation", "phase", "comparator", "limit", "unit",
    "disposition", "fault", "stage",
]
SHA_FILES = [
    "case_manifest.json", "expected.tsv", "third_party_memory_allowlist.json",
    "lsan.supp", "valgrind.supp",
]
PHASE_ORDER = {name: index for index, name in enumerate(
    ["setup", "warmup", "evaluate", "fault", "stop"])}


def require(condition, message):
    """Raise a stable validation error when one contract condition is false."""
    if not condition:
        raise ValueError(message)


def load_json(path):
    """Load one UTF-8 JSON object and reject a non-object root."""
    value = json.loads(path.read_text(encoding="utf-8"))
    require(isinstance(value, dict), f"{path}: root must be an object")
    return value


def digest(path):
    """Return the SHA-256 hex digest of one fixture file."""
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify_sha_manifest(path, expected_names=None):
    """Verify one two-column SHA manifest and optionally its exact path set."""
    entries = []
    for line in path.read_text(encoding="utf-8").splitlines():
        checksum, relative = line.split("  ", 1)
        require(checksum == digest(path.parent / relative),
                f"{path}: digest mismatch for {relative}")
        entries.append(relative)
    require(entries == sorted(entries), f"{path}: paths are not byte-sorted")
    if expected_names is not None:
        require(entries == sorted(expected_names), f"{path}: path set changed")


def verify_manifest(source_dir, data_dir):
    """Validate exact scenario fields, identities, workloads, and references."""
    manifest = load_json(data_dir / "case_manifest.json")
    require(manifest.get("schema_version") == 1, "manifest schema changed")
    presets = manifest.get("driver_presets")
    cases = manifest.get("cases")
    require(isinstance(presets, dict) and presets, "driver presets missing")
    require(isinstance(cases, list), "cases must be a list")
    require([case.get("id") for case in cases] == CASE_IDS,
            "case order or identity changed")
    for index, case in enumerate(cases):
        require(set(case) == CASE_FIELDS, f"{case.get('id')}: fields changed")
        require(case["seed"] == 6001 + index, f"{case['id']}: seed changed")
        require(case["scope"] in {"ikd", "local_map", "core", "ros2"},
                f"{case['id']}: invalid scope")
        require(case["driver"] in presets, f"{case['id']}: unknown driver")
        require(case["warmup_units"] >= 0 and case["evaluation_units"] > 0,
                f"{case['id']}: invalid workload")
        require(case["repetitions"] == 3, f"{case['id']}: repetitions changed")
        phases = case["driver_phases"]
        require(phases[0] == "setup" and phases[-1] == "stop",
                f"{case['id']}: phase endpoints changed")
        require(phases == sorted(phases, key=PHASE_ORDER.get),
                f"{case['id']}: phase order changed")
        require(case["covers"] and case["expected_case"] == case["id"],
                f"{case['id']}: coverage or expected mapping missing")
    for relative in manifest.get("fixture_references", []):
        require((source_dir / relative).is_file(), f"missing fixture {relative}")
    verify_sha_manifest(source_dir / "test/data/mapping_engine/SHA256SUMS")
    verify_sha_manifest(source_dir / "test/data/fast_lio_core/SHA256SUMS")


def verify_expected(data_dir):
    """Validate TSV vocabulary and require observations for every case."""
    with (data_dir / "expected.tsv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
        require(stream.closed is False, "expected stream closed during read")
    require(rows and list(rows[0]) == EXPECTED_HEADER, "expected header changed")
    covered = {row["case_id"] for row in rows}
    require(covered == set(CASE_IDS), "expected cases do not match manifest")
    for row in rows:
        require(row["comparator"] in {"eq", "le", "ge", "range", "ordered_prefix"},
                f"{row['case_id']}: invalid comparator")
        require(row["disposition"] in {"success", "atomic_reject", "fail_stop"},
                f"{row['case_id']}: invalid disposition")
        require(row["phase"] in PHASE_ORDER, f"{row['case_id']}: invalid phase")
        if "rss" in row["observation"] or "pss" in row["observation"]:
            require(row["limit"].startswith("d6_"),
                    f"{row['case_id']}: machine memory value became a fixture")


def parse_valgrind_blocks(path):
    """Return suppression names mapped to their ordered ``fun:`` frames."""
    blocks = {}
    current = []
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if line == "{":
            current = []
        elif line == "}":
            blocks[current[0]] = [item[4:] for item in current if item.startswith("fun:")]
            current = []
        elif current or line:
            current.append(line)
    return blocks


def verify_allowlist(data_dir):
    """Validate exact third-party counts and full suppression stack sequences."""
    allowlist = load_json(data_dir / "third_party_memory_allowlist.json")
    require(allowlist.get("schema_version") == 1, "allowlist schema changed")
    policy = allowlist["project_policy"]
    require(policy["allowed_project_frames"] == [] and
            policy["allowed_project_leak_bytes"] == 0,
            "project leak policy weakened")
    owners = allowlist["lsan"]["allowed_stack_owners"]
    suppression_lines = [line for line in
                         (data_dir / "lsan.supp").read_text(encoding="utf-8").splitlines()
                         if line.startswith("leak:")]
    require(suppression_lines == [f"leak:{owner}" for owner in owners],
            "LSan owner suppressions changed")
    require(all("fast_lio" not in line and "malloc" not in line and
                "operator new" not in line for line in suppression_lines),
            "LSan suppression became project-owned or generic")
    blocks = parse_valgrind_blocks(data_dir / "valgrind.supp")
    contexts = allowlist["valgrind"]["suppressed_contexts"]
    require(set(blocks) == {context["id"] for context in contexts},
            "Valgrind context set changed")
    for context in contexts:
        require(blocks[context["id"]] == context["stack"],
                f"{context['id']}: stack sequence changed")


def verify_bag_manifest(data_dir):
    """Validate protected-bag metadata without opening or hashing the bag."""
    lines = (data_dir / "mid360_content_manifest.tsv").read_text(
        encoding="utf-8").splitlines()
    require(len(lines) == 2, "bag manifest must contain exactly two files")
    for line in lines:
        relative, size, checksum = line.split("\t")
        require(not relative.startswith("/") and ".." not in Path(relative).parts,
                "bag path is not stable and relative")
        require(int(size) > 0 and len(checksum) == 64,
                "bag size or checksum is invalid")


def main():
    """Parse arguments and run every data-only phase-six contract check."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--source-dir", type=Path, required=True)
    args = parser.parse_args()
    source_dir = args.source_dir.resolve()
    data_dir = source_dir / "test/data/phase6_memory"
    verify_manifest(source_dir, data_dir)
    verify_expected(data_dir)
    verify_allowlist(data_dir)
    verify_bag_manifest(data_dir)
    verify_sha_manifest(data_dir / "SHA256SUMS", SHA_FILES)
    print("phase6 memory data contract: ok")


if __name__ == "__main__":
    main()
