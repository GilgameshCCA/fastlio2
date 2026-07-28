"""Frontend state and queue validation for legacy reference fixtures.

``validate_frontend(fixture, table, metadata, steps, expectations)`` checks
startup and post-sync snapshots against the independently replayed event model.
The fixture orchestrator passes the validated cloud metadata and the same
expectation tuple used for steps. This test-only layer depends only on shared
value types and must not call filter/cloud validators or production code.
"""

from typing import Mapping, Sequence, Tuple

from legacy_reference_validation_schema import (
    CloudKey,
    CsvTable,
    FRONTEND_STATES_HEADER,
    InputFixture,
    LegacyActionExpectation,
    boolean,
    close,
    finite,
    integer,
    require,
)


def validate_frontend(
    fixture: InputFixture,
    table: CsvTable,
    metadata: Mapping[CloudKey, Mapping[str, str]],
    steps: Sequence[Mapping[str, str]],
    expectations: Sequence[LegacyActionExpectation],
) -> None:
    """Validate every frontend snapshot against independently replayed state."""
    require(len(steps) == len(expectations),
            f"{table.name}: step/expectation count differs")
    grouped: dict = {}
    for row in table.rows:
        _validate_record_shape(row, table.name)
        snapshot = integer(row["snapshot_index"], table.name)
        require(snapshot <= len(expectations),
                f"{table.name}: snapshot index out of range")
        grouped.setdefault(snapshot, []).append(row)
    require(set(grouped) == set(range(len(expectations) + 1)),
            f"{table.name}: startup/action snapshots are incomplete")

    for snapshot in range(len(expectations) + 1):
        rows = grouped[snapshot]
        state_rows = [row for row in rows if row["record_kind"] == "state"]
        require(len(state_rows) == 1,
                f"{table.name}: snapshot {snapshot} needs one state row")
        state = state_rows[0]
        reference = _snapshot_reference(snapshot, expectations)
        _validate_snapshot_references(rows, reference, table.name)
        _validate_epoch(rows, fixture.initial_frontend.epoch, table.name)
        lidar_rows = [row for row in rows
                      if row["record_kind"] == "lidar_queue"]
        imu_rows = [row for row in rows
                    if row["record_kind"] == "imu_queue"]
        require(len(rows) == 1 + len(lidar_rows) + len(imu_rows),
                f"{table.name}: unknown frontend record_kind")
        ordered_lidar = _ordered_queue_rows(
            lidar_rows, "LiDAR", table.name)
        ordered_imu = _ordered_queue_rows(imu_rows, "IMU", table.name)
        if snapshot == 0:
            _validate_startup_state(fixture, state, table.name)
            expected_lidar_ids: Tuple[str, ...] = ()
            expected_imu_ids: Tuple[str, ...] = ()
            pending_frame_id = ""
        else:
            expected = expectations[snapshot - 1]
            _validate_dynamic_state(fixture, state, expected, table.name)
            expected_lidar_ids = expected.lidar_queue_ids
            expected_imu_ids = expected.imu_queue_ids
            pending_frame_id = expected.pending_frame_id
        _validate_lidar_queue(
            fixture, ordered_lidar, expected_lidar_ids, table.name)
        _validate_imu_queue(
            fixture, ordered_imu, expected_imu_ids, table.name)
        _validate_frontend_metadata(
            fixture, metadata, reference, expected_lidar_ids,
            pending_frame_id, table.name)


def _validate_record_shape(
    row: Mapping[str, str],
    label: str,
) -> None:
    """Require exact nonempty columns for one frontend long-table row kind."""
    common = set(FRONTEND_STATES_HEADER[:8])
    allowed = {
        "state": (
            set(FRONTEND_STATES_HEADER[:23]) - {"source_id"}),
        "lidar_queue": common | {"lidar_begin_time"},
        "imu_queue": common | set(FRONTEND_STATES_HEADER[24:]),
    }.get(row["record_kind"])
    require(allowed is not None,
            f"{label}: unknown frontend record_kind")
    for column in FRONTEND_STATES_HEADER:
        require(bool(row[column]) == (column in allowed),
                f"{label}: {row['record_kind']} column {column} shape differs")


def _snapshot_reference(
    snapshot: int,
    expectations: Sequence[LegacyActionExpectation],
) -> Tuple[int, int, int, str]:
    """Return the expected snapshot/sync/event/stage identity."""
    if snapshot == 0:
        return 0, -1, -1, "startup"
    expected = expectations[snapshot - 1]
    return snapshot, expected.sync_index, expected.event_index, "after_action"


def _validate_snapshot_references(
    rows: Sequence[Mapping[str, str]],
    reference: Tuple[int, int, int, str],
    label: str,
) -> None:
    """Require every state/detail row to carry one snapshot identity."""
    snapshot, sync_index, event_index, stage = reference
    for row in rows:
        require(integer(row["snapshot_index"], label) == snapshot,
                f"{label}: frontend snapshot reference differs")
        require(integer(row["sync_index"], label, -1) == sync_index,
                f"{label}: frontend sync reference differs")
        require(integer(row["event_index"], label, -1) == event_index,
                f"{label}: frontend event reference differs")
        require(row["stage"] == stage,
                f"{label}: frontend stage differs")


def _ordered_queue_rows(
    rows: Sequence[Mapping[str, str]],
    kind: str,
    label: str,
) -> Tuple[Mapping[str, str], ...]:
    """Return one queue in exact consecutive queue-index order."""
    ordered = sorted(
        rows, key=lambda row: integer(row["queue_index"], label))
    indices = [integer(row["queue_index"], label) for row in ordered]
    require(indices == list(range(len(ordered))),
            f"{label}: {kind} queue indices differ")
    return tuple(ordered)


def _validate_state_values(
    fixture: InputFixture,
    state: Mapping[str, str],
    label: str,
) -> None:
    """Validate typed frontend scalar fields and the configured offset."""
    for column in (
        "lidar_pending", "self_sync_enabled", "self_sync_established",
    ):
        boolean(state[column], f"{label} {column}")
    for column in (
        "fixed_offset", "self_sync_offset", "last_lidar_time",
        "last_corrected_imu_time", "lidar_mean_scan_time",
        "pending_lidar_end_time",
    ):
        finite(state[column], f"{label} {column}")
    for column in (
        "scan_statistics_count", "lidar_callback_count", "imu_callback_count",
        "queued_frame_count", "queued_point_count", "queued_imu_count",
    ):
        integer(state[column], f"{label} {column}")
    require(integer(state["queue_index"], label, -1) == -1,
            f"{label}: state queue index differs")
    require(not state["source_id"], f"{label}: state source id is not empty")
    require(close(finite(state["fixed_offset"], label),
                  fixture.fixed_offset, 1e-12),
            f"{label}: fixed offset differs from input")


def _validate_epoch(
    rows: Sequence[Mapping[str, str]],
    expected: int,
    label: str,
) -> None:
    """Require every state/detail row to carry the current epoch identity."""
    for row in rows:
        require(integer(row["epoch_id"], f"{label} epoch") == expected,
                f"{label}: frontend epoch differs")


def _validate_startup_state(
    fixture: InputFixture,
    state: Mapping[str, str],
    label: str,
) -> None:
    """Map logical valid flags onto the fresh legacy frontend sentinels."""
    initial = fixture.initial_frontend
    _validate_state_values(fixture, state, label)
    expected_last_lidar = (
        initial.last_lidar_time if initial.last_lidar_valid else 0.0)
    expected_last_imu = (
        initial.last_corrected_imu_time
        if initial.last_corrected_imu_valid else -1.0)
    expected = {
        "lidar_pending": initial.lidar_pending,
        "self_sync_enabled": fixture.self_sync_enabled,
        "self_sync_established": initial.self_sync_established,
        "self_sync_offset": initial.self_sync_offset,
        "last_lidar_time": expected_last_lidar,
        "last_corrected_imu_time": expected_last_imu,
        "lidar_mean_scan_time": initial.lidar_mean_scan_time,
        "pending_lidar_end_time": 0.0,
        "scan_statistics_count": initial.scan_statistics_count,
        "lidar_callback_count": initial.lidar_callback_count,
        "imu_callback_count": initial.imu_callback_count,
        "queued_frame_count": initial.queued_frame_count,
        "queued_point_count": initial.queued_point_count,
        "queued_imu_count": initial.queued_imu_count,
    }
    _validate_expected_state(state, expected, "startup", label)


def _validate_expected_state(
    state: Mapping[str, str],
    expected: Mapping[str, float],
    stage: str,
    label: str,
) -> None:
    """Compare typed frontend scalar fields with one expected state."""
    boolean_fields = {
        "lidar_pending", "self_sync_enabled", "self_sync_established",
    }
    integer_fields = {
        "scan_statistics_count", "lidar_callback_count", "imu_callback_count",
        "queued_frame_count", "queued_point_count", "queued_imu_count",
    }
    for column, value in expected.items():
        if column in boolean_fields:
            actual = boolean(state[column], f"{label} {column}")
        elif column in integer_fields:
            actual = integer(state[column], f"{label} {column}")
        else:
            actual = finite(state[column], f"{label} {column}")
        require(close(float(actual), float(value), 1e-12),
                f"{label}: {stage} {column} differs")


def _queued_point_count(
    fixture: InputFixture,
    frame_ids: Sequence[str],
) -> int:
    """Return the exact retained point count in a replayed LiDAR queue."""
    return sum(
        len(fixture.lidars[frame_id].expected_point_indices)
        for frame_id in frame_ids
    )


def _validate_dynamic_state(
    fixture: InputFixture,
    state: Mapping[str, str],
    expected: LegacyActionExpectation,
    label: str,
) -> None:
    """Close one post-sync scalar state against independent event replay."""
    _validate_state_values(fixture, state, label)
    values = {
        "lidar_pending": int(bool(expected.pending_frame_id)),
        "self_sync_enabled": fixture.self_sync_enabled,
        "self_sync_established":
            fixture.initial_frontend.self_sync_established,
        "self_sync_offset": fixture.initial_frontend.self_sync_offset,
        "last_lidar_time": expected.last_lidar_time,
        "last_corrected_imu_time": expected.last_corrected_imu_time,
        "lidar_mean_scan_time": expected.lidar_mean_scan_time,
        "pending_lidar_end_time": expected.pending_lidar_end_time,
        "scan_statistics_count": expected.scan_statistics_count,
        "lidar_callback_count": expected.lidar_callback_count,
        "imu_callback_count": expected.imu_callback_count,
        "queued_frame_count": len(expected.lidar_queue_ids),
        "queued_point_count":
            _queued_point_count(fixture, expected.lidar_queue_ids),
        "queued_imu_count": len(expected.imu_queue_ids),
    }
    _validate_expected_state(state, values, "post-sync", label)


def _validate_lidar_queue(
    fixture: InputFixture,
    rows: Sequence[Mapping[str, str]],
    expected_ids: Sequence[str],
    label: str,
) -> None:
    """Validate exact post-sync LiDAR queue identities and begin times."""
    require(len(rows) == len(expected_ids),
            f"{label}: LiDAR queue detail count differs")
    for row, frame_id in zip(rows, expected_ids):
        require(row["source_id"] == frame_id,
                f"{label}: queued LiDAR identity differs")
        source = fixture.lidars[frame_id]
        require(close(finite(row["lidar_begin_time"], label),
                      source.begin_time, 1e-12),
                f"{label}: queued LiDAR time differs")


def _validate_imu_queue(
    fixture: InputFixture,
    rows: Sequence[Mapping[str, str]],
    expected_ids: Sequence[str],
    label: str,
) -> None:
    """Validate exact post-sync IMU queue identities, times, and values."""
    require(len(rows) == len(expected_ids),
            f"{label}: IMU queue detail count differs")
    for row, sample_id in zip(rows, expected_ids):
        require(row["source_id"] == sample_id,
                f"{label}: queued IMU identity differs")
        source = fixture.imus[sample_id]
        actual = (
            finite(row["imu_timestamp"], label),
            *(finite(row[column], label)
              for column in ("acc_x", "acc_y", "acc_z",
                             "gyr_x", "gyr_y", "gyr_z")),
        )
        expected = (source.corrected_time, *source.values)
        require(all(close(left, right, 1e-12)
                    for left, right in zip(actual, expected)),
                f"{label}: queued IMU differs from input")


def _validate_frontend_metadata(
    fixture: InputFixture,
    metadata: Mapping[CloudKey, Mapping[str, str]],
    reference: Tuple[int, int, int, str],
    queued_frame_ids: Sequence[str],
    pending_frame_id: str,
    label: str,
) -> None:
    """Require exact frontend queue/pending cloud keys and point counts."""
    snapshot, sync_index, event_index, _ = reference
    expected = {
        (
            snapshot, sync_index, event_index, "input", "frontend_queue",
            queue_index, frame_id,
        )
        for queue_index, frame_id in enumerate(queued_frame_ids)
    }
    if pending_frame_id:
        expected.add((
            snapshot, sync_index, event_index, "input", "frontend_pending",
            0, pending_frame_id,
        ))
    actual = {
        key for key in metadata
        if key[0] == snapshot and key[3] == "input" and
        key[4] in {"frontend_queue", "frontend_pending"}
    }
    require(actual == expected,
            f"{label}: frontend queue/pending metadata keys differ")
    for key in expected:
        point_count = len(
            fixture.lidars[key[6]].expected_point_indices)
        require(integer(metadata[key]["point_count"], label) == point_count,
                f"{label}: frontend metadata point count differs")
