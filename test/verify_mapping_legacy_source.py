#!/usr/bin/env python3
"""Verify the frozen phase-3 legacy mapping source characterization."""

from __future__ import annotations

import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
MANIFEST_PATH = (
    REPOSITORY_ROOT
    / "test"
    / "data"
    / "mapping_engine"
    / "legacy_characterization.json"
)


def require_ordered_fragments(text: str, fragments: list[str], label: str) -> None:
    """Require every literal fragment once in the declared source order."""

    cursor = 0
    for fragment in fragments:
        position = text.find(fragment, cursor)
        if position < 0:
            raise ValueError(f"{label}: missing or out-of-order fragment: {fragment}")
        cursor = position + len(fragment)


def read_baseline_file(path: str, baseline: str) -> bytes:
    """Read one guarded file from the frozen superproject/submodule commit."""

    if path.startswith("include/ikd-Tree/"):
        submodule_commit = subprocess.check_output(
            ["git", "rev-parse", f"{baseline}:include/ikd-Tree"],
            cwd=REPOSITORY_ROOT,
            text=True,
        ).strip()
        relative = path.removeprefix("include/ikd-Tree/")
        return subprocess.check_output(
            ["git", "show", f"{submodule_commit}:{relative}"],
            cwd=REPOSITORY_ROOT / "include/ikd-Tree",
        )
    return subprocess.check_output(
        ["git", "show", f"{baseline}:{path}"],
        cwd=REPOSITORY_ROOT,
    )


def validate_regions(
    manifest: dict[str, object],
    source_cache: dict[str, str],
) -> None:
    """Validate that every migration region has a real range, owner, and cases."""

    for region in manifest["source_regions"]:
        line_count = len(source_cache[region["path"]].splitlines())
        start = region["start_line"]
        end = region["end_line"]
        if start < 1 or end < start or end > line_count:
            raise ValueError(f"{region['name']}: invalid source range {start}-{end}")
        if not region["target_module"] or not region["cases"]:
            raise ValueError(f"{region['name']}: missing target module or fixture cases")


def validate_global_inventory(manifest: dict[str, object], source_text: str) -> None:
    """Require unique, source-backed entries for every declared global group."""

    seen: set[str] = set()
    for group in manifest["global_state_groups"]:
        for field in (
            "producer",
            "consumer",
            "lifecycle",
            "logical_limit",
            "output_role",
            "target_owner",
        ):
            if not group[field]:
                raise ValueError(f"{group['name']}: missing {field}")
        for symbol in group["symbols"]:
            if symbol in seen:
                raise ValueError(f"duplicate global inventory symbol: {symbol}")
            if not re.search(rf"\b{re.escape(symbol)}\b", source_text):
                raise ValueError(f"global inventory symbol missing from source: {symbol}")
            seen.add(symbol)

    if len(seen) != 100:
        raise ValueError(f"expected 100 inventoried global symbols, found {len(seen)}")


def main() -> int:
    """Load the manifest and enforce hashes, source guards, and mapping metadata."""

    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    baseline = manifest["baseline_commit"]
    if baseline != "e780358802570641fdc8cfe1e3c03ad7e95429fe":
        raise ValueError("unexpected phase-3 planning baseline")

    source_cache: dict[str, str] = {}
    for guarded in manifest["guarded_files"]:
        source_bytes = read_baseline_file(guarded["path"], baseline)
        actual = hashlib.sha256(source_bytes).hexdigest()
        if actual != guarded["sha256"]:
            raise ValueError(
                f"{guarded['path']}: SHA-256 {actual} != {guarded['sha256']}"
            )
        source_cache[guarded["path"]] = source_bytes.decode("utf-8")

    for guard in manifest["source_guards"]:
        text = source_cache.get(guard["path"])
        if text is None:
            text = read_baseline_file(
                guard["path"], baseline
            ).decode("utf-8")
            source_cache[guard["path"]] = text
        require_ordered_fragments(
            text, guard["ordered_fragments"], guard["path"]
        )

    validate_regions(manifest, source_cache)
    validate_global_inventory(manifest, source_cache["src/laserMapping.cpp"])

    if len(manifest["early_returns_and_breaks"]) != 6:
        raise ValueError("legacy downstream early-return inventory is incomplete")
    print(
        "legacy mapping source characterization passed: "
        f"{len(manifest['source_regions'])} regions, "
        f"{len(manifest['global_state_groups'])} state groups"
    )
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (
        OSError,
        KeyError,
        TypeError,
        ValueError,
        json.JSONDecodeError,
        subprocess.CalledProcessError,
    ) as error:
        print(f"legacy mapping source characterization failed: {error}", file=sys.stderr)
        sys.exit(1)
