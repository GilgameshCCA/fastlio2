"""Cloud, metadata, and motion-evidence validation for legacy fixtures.

Public interface: ``validate_clouds()`` checks both cloud long tables and
returns their keyed rows; ``validate_behavior()`` checks final stationary or
motion evidence. The orchestrator passes ``validate_clouds()`` the same
replayed action expectations used for steps and frontend.

Input identities come from ordered retained raw-point indices; output identity
uses unique curvature because the old processor may sort points. Boundaries:
this test-only module depends only on shared schema values, never imports
another validator, performs no file I/O, and must not be used by production.
"""

from typing import Dict, List, Mapping, Sequence, Tuple

from legacy_reference_validation_schema import (
    ALLOWED_CLOUDS,
    CLOUD_METADATA_HEADER,
    CloudKey,
    CsvTable,
    InputFixture,
    InputLidar,
    LegacyActionExpectation,
    POINT_VALUE_COLUMNS,
    boolean,
    changed,
    close,
    finite,
    integer,
    require,
)


def _cloud_key(row: Mapping[str, str], label: str) -> CloudKey:
    """Parse one long-table cloud identity and validate its allowed scope."""
    key = (
        integer(row["snapshot_index"], label),
        integer(row["sync_index"], label),
        integer(row["event_index"], label),
        row["cloud_kind"],
        row["cloud_scope"],
        integer(row["cloud_index"], label),
        row["source_frame_id"],
    )
    require((key[3], key[4]) in ALLOWED_CLOUDS,
            f"{label}: invalid cloud kind/scope")
    require(bool(key[6]), f"{label}: empty source frame id")
    return key


def _validate_input_points(
    rows: Sequence[Mapping[str, str]],
    source: InputLidar,
    label: str,
) -> None:
    """Require the exact ordered preprocessed point sequence from the input."""
    expected_indices = source.expected_point_indices
    require(len(rows) == len(expected_indices),
            f"{label}: input point count differs from expected preprocessing")
    for point_index, (row, raw_index) in enumerate(
            zip(rows, expected_indices)):
        require(integer(row["point_index"], f"{label} point index")
                == point_index,
                f"{label}: input point order differs")
        candidate = source.points[raw_index]
        actual = tuple(
            finite(row[column], f"{label} input point")
            for column in ("x", "y", "z", "intensity", "curvature")
        )
        expected = (
            *candidate.xyz, candidate.intensity, candidate.curvature)
        require(all(close(left, right, 1e-6)
                    for left, right in zip(actual, expected)),
                f"{label}: input point differs from expected raw identity")


def _validate_source_metadata(
    source: InputLidar,
    metadata: Mapping[str, str],
    label: str,
) -> None:
    """Require exact default or test-only overridden PCL cloud metadata."""
    override = source.cloud_override
    header_sequence = override.header_sequence if override else 0
    header_stamp = override.header_stamp if override else 0
    header_frame_id = override.header_frame_id if override else ""
    width = override.width if override else len(source.expected_point_indices)
    height = override.height if override else 1
    is_dense = override.is_dense if override else 1
    origin = override.origin if override else (0.0, 0.0, 0.0, 0.0)
    orientation = (
        override.orientation if override else (0.0, 0.0, 0.0, 1.0))
    require(integer(metadata["header_sequence"], label)
            == header_sequence, f"{label}: header sequence differs")
    require(integer(metadata["header_stamp"], label)
            == header_stamp, f"{label}: header stamp differs")
    require(metadata["header_frame_id"] == header_frame_id,
            f"{label}: header frame differs")
    require(integer(metadata["width"], label) == width and
            integer(metadata["height"], label) == height,
            f"{label}: source shape differs")
    require(boolean(metadata["is_dense"], label) == is_dense,
            f"{label}: is_dense differs")
    actual_pose = tuple(
        finite(metadata[column], label)
        for column in (
            "origin_x", "origin_y", "origin_z", "origin_w",
            "orientation_x", "orientation_y", "orientation_z",
            "orientation_w",
        )
    )
    require(all(close(left, right, 1e-6)
                for left, right in zip(
                    actual_pose, (*origin, *orientation))),
            f"{label}: sensor pose metadata differs")


def _validate_empty_output_metadata(
    metadata: Mapping[str, str],
    label: str,
) -> None:
    """Require the exact default-constructed PCL metadata of an empty output."""
    expected_integers = {
        "header_sequence": 0,
        "header_stamp": 0,
        "width": 0,
        "height": 0,
        "is_dense": 1,
        "point_count": 0,
    }
    require(not metadata["header_frame_id"],
            f"{label}: empty output header frame differs")
    for column, expected in expected_integers.items():
        require(integer(metadata[column], f"{label} {column}") == expected,
                f"{label}: empty output {column} differs")
    expected_pose = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    actual_pose = tuple(
        finite(metadata[column], label)
        for column in CLOUD_METADATA_HEADER[13:21]
    )
    require(all(close(left, right, 1e-6)
                for left, right in zip(actual_pose, expected_pose)),
            f"{label}: empty output sensor pose differs")


def _curvature_map(
    rows: Sequence[Mapping[str, str]],
    label: str,
) -> Mapping[float, Mapping[str, str]]:
    """Index points by unique curvature, the old processor's stable identity."""
    result: Dict[float, Mapping[str, str]] = {}
    for row in rows:
        curvature = finite(row["curvature"], f"{label} curvature")
        require(curvature not in result,
                f"{label}: curvature identity is not unique")
        result[curvature] = row
    return result


def _validate_input_normals(
    source: InputLidar,
    rows: Sequence[Mapping[str, str]],
    label: str,
) -> None:
    """Require exact default or overridden normals in one input cloud."""
    override = source.cloud_override
    expected_normals = (
        override.normals if override else
        tuple((0.0, 0.0, 0.0) for _ in source.expected_point_indices)
    )
    require(len(rows) == len(expected_normals),
            f"{label}: input normal count differs")
    for point, expected in zip(rows, expected_normals):
        actual = tuple(
            finite(point[column], label)
            for column in ("normal_x", "normal_y", "normal_z")
        )
        require(all(close(left, right, 1e-6)
                    for left, right in zip(actual, expected)),
                f"{label}: input point normal differs")


def _validate_metadata_row(
    row: Mapping[str, str],
    key: CloudKey,
    point_groups: Mapping[CloudKey, Sequence[Mapping[str, str]]],
    fixture: InputFixture,
    steps: Sequence[Mapping[str, str]],
    label: str,
) -> None:
    """Validate one metadata row, its points, source, and snapshot reference."""
    for column in ("header_sequence", "header_stamp", "width", "height"):
        integer(row[column], f"{label} {column}")
    boolean(row["is_dense"], f"{label} is_dense")
    for column in CLOUD_METADATA_HEADER[13:21]:
        finite(row[column], f"{label} {column}")
    count = integer(row["point_count"], f"{label} point_count")
    width = integer(row["width"], f"{label} width")
    height = integer(row["height"], f"{label} height")
    require(width * height == count,
            f"{label}: width*height differs from point_count")
    points = point_groups.get(key, ())
    require(len(points) == count, f"{label}: metadata/point count differs")
    indices = [integer(item["point_index"], label) for item in points]
    require(indices == list(range(count)),
            f"{label}: point indices are not consecutive")

    snapshot, sync_index, event_index = key[:3]
    require(1 <= snapshot <= len(steps), f"{label}: snapshot out of range")
    step = steps[snapshot - 1]
    require(sync_index == snapshot - 1,
            f"{label}: sync/snapshot reference differs")
    require(event_index == integer(step["event_index"], "step event"),
            f"{label}: event reference differs")
    source = fixture.lidars.get(key[6])
    require(source is not None, f"{label}: unknown source frame")
    if key[3] == "input":
        _validate_input_points(points, source, label)
        _curvature_map(points, f"{label} input cloud")
        _validate_source_metadata(source, row, label)
        _validate_input_normals(source, points, label)
    elif count:
        _validate_source_metadata(source, row, label)
    else:
        _validate_empty_output_metadata(row, label)
    if key[4] in {"group", "frontend_pending", "processor"}:
        require(key[5] == 0, f"{label}: singleton cloud index is not zero")


def validate_clouds(
    fixture: InputFixture,
    points: CsvTable,
    metadata: CsvTable,
    steps: Sequence[Mapping[str, str]],
    expectations: Sequence[LegacyActionExpectation],
) -> Tuple[
        Mapping[CloudKey, Tuple[Mapping[str, str], ...]],
        Mapping[CloudKey, Mapping[str, str]],
]:
    """Validate point/metadata keys, counts, ranges, references, and scopes."""
    mutable_groups: Dict[CloudKey, List[Mapping[str, str]]] = {}
    for row in points.rows:
        key = _cloud_key(row, points.name)
        mutable_groups.setdefault(key, []).append(row)
        for column in POINT_VALUE_COLUMNS:
            finite(row[column], f"{points.name} {column}")
    point_groups = {key: tuple(rows)
                    for key, rows in mutable_groups.items()}

    metadata_by_key: Dict[CloudKey, Mapping[str, str]] = {}
    for row in metadata.rows:
        key = _cloud_key(row, metadata.name)
        require(key not in metadata_by_key,
                f"{metadata.name}: duplicate cloud metadata key")
        metadata_by_key[key] = row
        _validate_metadata_row(
            row, key, point_groups, fixture, steps, metadata.name)
    expected_keys = _expected_metadata_keys(expectations)
    require(set(metadata_by_key) == expected_keys,
            f"{metadata.name}: cloud key inventory differs")
    require(set(point_groups) <= expected_keys,
            f"{points.name}: point rows lack expected cloud metadata")
    _validate_action_clouds(
        metadata_by_key, point_groups, expectations, metadata.name)
    return point_groups, metadata_by_key


def _expected_metadata_keys(
    expectations: Sequence[LegacyActionExpectation],
) -> set:
    """Build the exact group/output/queue/pending metadata key inventory."""
    keys = set()
    for expected in expectations:
        prefix = (
            expected.sync_index + 1,
            expected.sync_index,
            expected.event_index,
        )
        if expected.lidar_selected:
            keys.add((
                *prefix, "input", "group", 0, expected.group_frame_id))
        if expected.processor_called:
            keys.add((
                *prefix, "output", "processor", 0,
                expected.group_frame_id))
        for queue_index, frame_id in enumerate(expected.lidar_queue_ids):
            keys.add((
                *prefix, "input", "frontend_queue", queue_index, frame_id))
        if expected.pending_frame_id:
            keys.add((
                *prefix, "input", "frontend_pending", 0,
                expected.pending_frame_id))
    return keys


def _validate_action_clouds(
    metadata: Mapping[CloudKey, Mapping[str, str]],
    points: Mapping[CloudKey, Sequence[Mapping[str, str]]],
    expectations: Sequence[LegacyActionExpectation],
    label: str,
) -> None:
    """Validate selected-group and processor-output presence for each action."""
    for expected in expectations:
        prefix = (
            expected.sync_index + 1,
            expected.sync_index,
            expected.event_index,
        )
        group_key = (
            *prefix, "input", "group", 0, expected.group_frame_id)
        require((group_key in metadata) == expected.lidar_selected,
                f"{label}: group cloud presence differs")
        if expected.lidar_selected:
            require(integer(metadata[group_key]["point_count"], label)
                    == expected.group_point_count,
                    f"{label}: group point count differs from input events")
        output_key = (
            *prefix, "output", "processor", 0, expected.group_frame_id)
        require((output_key in metadata) == expected.processor_called,
                f"{label}: processor cloud presence differs")
        if not expected.processor_called:
            continue
        output_count = integer(metadata[output_key]["point_count"], label)
        require((output_count > 0) == bool(expected.output_written),
                f"{label}: output count/written flag differs")
        input_count = integer(metadata[group_key]["point_count"], label)
        require(output_count == (
            input_count if expected.output_written else 0),
                f"{label}: processor output is not complete")
        if expected.output_written:
            _validate_written_output(
                metadata[group_key], metadata[output_key],
                points[group_key], points[output_key], label)


def _validate_written_output(
    input_metadata: Mapping[str, str],
    output_metadata: Mapping[str, str],
    input_points: Sequence[Mapping[str, str]],
    output_points: Sequence[Mapping[str, str]],
    label: str,
) -> None:
    """Require a written cloud to preserve every non-xyz field and point."""
    exact_metadata = (
        "header_sequence", "header_stamp", "header_frame_id",
        "width", "height", "is_dense", "point_count",
    )
    for column in exact_metadata:
        require(output_metadata[column] == input_metadata[column],
                f"{label}: output metadata {column} differs")
    float_metadata = (
        "origin_x", "origin_y", "origin_z", "origin_w",
        "orientation_x", "orientation_y", "orientation_z", "orientation_w",
    )
    for column in float_metadata:
        require(close(finite(output_metadata[column], label),
                      finite(input_metadata[column], label), 1e-6),
                f"{label}: output metadata {column} differs")

    inputs = _curvature_map(input_points, f"{label} input group")
    outputs = _curvature_map(output_points, f"{label} processor output")
    require(set(outputs) == set(inputs),
            f"{label}: output curvature set differs from input")
    output_order = tuple(
        finite(point["curvature"], f"{label} output curvature")
        for point in output_points
    )
    require(output_order == tuple(sorted(inputs)),
            f"{label}: processor output curvature order differs")
    for curvature, output in outputs.items():
        source = inputs[curvature]
        for column in (
            "intensity", "normal_x", "normal_y", "normal_z", "curvature",
        ):
            require(close(finite(output[column], label),
                          finite(source[column], label), 1e-6),
                    f"{label}: output point {column} differs")


def validate_behavior(
    case_id: str,
    steps: Sequence[Mapping[str, str]],
    states: Sequence[Sequence[float]],
    covariances: Sequence[Sequence[float]],
    points: Mapping[CloudKey, Sequence[Mapping[str, str]]],
) -> None:
    """Require stationary output and stronger nontrivial motion evidence."""
    written = [
        index for index, step in enumerate(steps)
        if boolean(step["legacy_output_written"], "output_written")
    ]
    if "motion" not in case_id:
        require(bool(written), f"{case_id}: no final processor output")
        require(written[-1] == len(steps) - 1,
                f"{case_id}: final sync did not write output")
        return
    require(len(written) >= 2 and written[-2:]
            == [len(steps) - 2, len(steps) - 1],
            f"{case_id}: final two propagation groups did not write output")
    before_first_written = written[0]
    final_snapshot = len(steps)
    require(
        (changed(states[0], states[final_snapshot]) or
         changed(covariances[0], covariances[final_snapshot])) and
        (changed(states[before_first_written], states[final_snapshot]) or
         changed(covariances[before_first_written],
                 covariances[final_snapshot])),
        f"{case_id}: final X/P has no nontrivial propagation change",
    )
    require(_has_transformed_point(written, steps, points),
            f"{case_id}: no output point was transformed")


def _has_transformed_point(
    written: Sequence[int],
    steps: Sequence[Mapping[str, str]],
    points: Mapping[CloudKey, Sequence[Mapping[str, str]]],
) -> bool:
    """Match unique curvature identities and detect genuine xyz movement."""
    for sync_index in written:
        step = steps[sync_index]
        prefix = (
            sync_index + 1, sync_index,
            integer(step["event_index"], "step event"),
        )
        input_key = (*prefix, "input", "group", 0, step["group_frame_id"])
        output_key = (
            *prefix, "output", "processor", 0, step["group_frame_id"])
        inputs = _curvature_map(points.get(input_key, ()), "input group")
        outputs = _curvature_map(points.get(output_key, ()), "output cloud")
        require(set(outputs) <= set(inputs),
                "output curvature identities differ from input group")
        for curvature, output in outputs.items():
            source = inputs[curvature]
            if any(abs(finite(output[column], "output xyz") -
                       finite(source[column], "input xyz")) > 1e-6
                   for column in ("x", "y", "z")):
                return True
    return False
