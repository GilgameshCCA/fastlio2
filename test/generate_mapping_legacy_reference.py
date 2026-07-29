#!/usr/bin/env python3
"""Generate temporary phase-3 reference slices from locked legacy sources.

The generated include contains exact planning-baseline mapping function bodies
with the two approved D3-10 scratch resizes.  The generated ikd-Tree source
contains only the approved D3-12 sentinel ownership repair.  This generator
must not edit production source, generate final fixtures directly, or survive
task 1.5.
"""

from __future__ import annotations

import argparse
import hashlib
from pathlib import Path


EXPECTED_SOURCE_SHA256 = (
    "458f3e267ebc4da026373b61ea9899642fdf70d298c6167eea7d933ba5753a5c"
)
EXPECTED_IKDTREE_SHA256 = (
    "ec3cbbbb6386eb6c68f9aa081c48b5d62209ada44fe167a002d4e3b112a1ea9f"
)
FUNCTION_SIGNATURES = (
    "void pointBodyToWorld_ikfom(",
    "void pointBodyToWorld(PointType",
    "template<typename T>\nvoid pointBodyToWorld(",
    "void RGBpointBodyToWorld(",
    "void RGBpointBodyLidarToIMU(",
    "void points_cache_collect()",
    "void lasermap_fov_segment()",
    "void map_incremental()",
    "void h_share_model(",
)
D3_10_REPLACEMENTS = (
    (
        "laserCloudOri->clear(); ",
        "laserCloudOri->resize(feats_down_size); ",
    ),
    (
        "corr_normvect->clear(); ",
        "corr_normvect->resize(feats_down_size); ",
    ),
)
COVARIANCE_GUARDS = (
    "auto P = kf.get_P();",
    "int k = i < 3 ? i + 3 : i - 3;",
    "odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);",
    "odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);",
)
IKDTREE_DESTRUCTOR_ORIGINAL = """\
    delete_tree_nodes(&Root_Node);
    PointVector().swap(PCL_Storage);"""
IKDTREE_DESTRUCTOR_REPLACEMENT = """\
    delete_tree_nodes(&Root_Node);
    if (STATIC_ROOT_NODE != nullptr)
    {
        pthread_mutex_destroy(&(STATIC_ROOT_NODE->push_down_mutex_lock));
        delete STATIC_ROOT_NODE;
        STATIC_ROOT_NODE = nullptr;
    }
    PointVector().swap(PCL_Storage);"""
IKDTREE_BUILD_ORIGINAL = """\
    if (Root_Node != nullptr)
    {
        delete_tree_nodes(&Root_Node);
    }
    if (point_cloud.size() == 0)"""
IKDTREE_BUILD_REPLACEMENT = """\
    if (Root_Node != nullptr)
    {
        delete_tree_nodes(&Root_Node);
    }
    if (STATIC_ROOT_NODE != nullptr)
    {
        pthread_mutex_destroy(&(STATIC_ROOT_NODE->push_down_mutex_lock));
        delete STATIC_ROOT_NODE;
        STATIC_ROOT_NODE = nullptr;
    }
    if (point_cloud.size() == 0)"""


def sha256_bytes(data: bytes) -> str:
    """Return the lowercase SHA-256 digest for one byte string."""

    return hashlib.sha256(data).hexdigest()


def extract_function(source: str, signature: str) -> str:
    """Extract one exact function or template definition by balanced braces."""

    start = source.find(signature)
    if start < 0:
        raise ValueError(f"missing legacy function signature: {signature}")
    opening = source.find("{", start + len(signature))
    if opening < 0:
        raise ValueError(f"missing opening brace after: {signature}")

    depth = 0
    for position in range(opening, len(source)):
        character = source[position]
        if character == "{":
            depth += 1
        elif character == "}":
            depth -= 1
            if depth == 0:
                return source[start : position + 1]
    raise ValueError(f"unterminated legacy function: {signature}")


def require_ordered_fragments(source: str, fragments: tuple[str, ...]) -> None:
    """Require exact source fragments in their declared order."""

    cursor = 0
    for fragment in fragments:
        position = source.find(fragment, cursor)
        if position < 0:
            raise ValueError(f"missing or out-of-order source guard: {fragment}")
        cursor = position + len(fragment)


def apply_d3_10(functions: list[str]) -> list[str]:
    """Apply only the two approved size-correct scratch substitutions."""

    patched = "\n\n".join(functions)
    for original, replacement in D3_10_REPLACEMENTS:
        if patched.count(original) != 1:
            raise ValueError(f"D3-10 source occurrence changed: {original}")
        patched = patched.replace(original, replacement, 1)
    return patched.split("\n\n")


def generate(source_path: Path, output_path: Path) -> None:
    """Validate the baseline and write its temporary generated function slice."""

    source_bytes = source_path.read_bytes()
    actual_sha256 = sha256_bytes(source_bytes)
    if actual_sha256 != EXPECTED_SOURCE_SHA256:
        raise ValueError(
            f"legacy source SHA-256 {actual_sha256} != "
            f"{EXPECTED_SOURCE_SHA256}"
        )

    source = source_bytes.decode("utf-8")
    require_ordered_fragments(source, COVARIANCE_GUARDS)
    functions = [
        extract_function(source, signature)
        for signature in FUNCTION_SIGNATURES
    ]
    functions = apply_d3_10(functions)

    generated = (
        "// Generated from the locked phase-3 planning baseline.\n"
        "// D3-10: only the two effective-point scratch clears become resizes.\n\n"
        + "\n\n".join(functions)
        + "\n"
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(generated, encoding="utf-8", newline="\n")


def generate_ikdtree(source_path: Path, output_path: Path) -> None:
    """Write the locked ikd-Tree source with only D3-12 ownership repairs."""

    source_bytes = source_path.read_bytes()
    actual_sha256 = sha256_bytes(source_bytes)
    if actual_sha256 != EXPECTED_IKDTREE_SHA256:
        raise ValueError(
            f"ikd-Tree source SHA-256 {actual_sha256} != "
            f"{EXPECTED_IKDTREE_SHA256}"
        )

    source = source_bytes.decode("utf-8")
    replacements = (
        (IKDTREE_DESTRUCTOR_ORIGINAL, IKDTREE_DESTRUCTOR_REPLACEMENT),
        (IKDTREE_BUILD_ORIGINAL, IKDTREE_BUILD_REPLACEMENT),
    )
    for original, replacement in replacements:
        if source.count(original) != 1:
            raise ValueError(
                "D3-12 ikd-Tree ownership source occurrence changed"
            )
        source = source.replace(original, replacement, 1)

    generated = (
        "// Generated from the locked phase-3 planning baseline.\n"
        "// D3-12: release only replaced and final static-root sentinels.\n"
        + source
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(generated, encoding="utf-8", newline="\n")


def parse_arguments() -> argparse.Namespace:
    """Parse the explicit source and generated-output paths."""

    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--ikdtree-source", required=True, type=Path)
    parser.add_argument("--ikdtree-output", required=True, type=Path)
    return parser.parse_args()


def main() -> int:
    """Generate the guarded reference slice and report its output path."""

    arguments = parse_arguments()
    generate(arguments.source, arguments.output)
    generate_ikdtree(
        arguments.ikdtree_source,
        arguments.ikdtree_output,
    )
    print(f"generated mapping legacy reference slice: {arguments.output}")
    print(
        "generated mapping legacy ikd-Tree slice: "
        f"{arguments.ikdtree_output}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
