"""Filter, action, and grouped-IMU validation for legacy fixtures.

``build_action_expectations(fixture)`` independently replays ordered input
events; the ``validate_*`` functions compare steps, grouped IMU, and complete
EKF X/P snapshots with that replay. Typical callers build expectations once
and pass them to ``validate_steps`` and ``validate_group_imus``. This test-only
layer must not import cloud/frontend validators or be used by production code.
"""

import math
from typing import List, Mapping, Sequence, Tuple

from legacy_reference_validation_io import rows_by_index
from legacy_reference_validation_schema import (
    CsvTable,
    GROUP_IMUS_HEADER,
    InputFixture,
    InputLidar,
    LegacyActionExpectation,
    STATE_VALUE_COLUMNS,
    boolean,
    close,
    finite,
    integer,
    require,
)


def _ordered_input_events(
    fixture: InputFixture,
) -> Tuple[Tuple[int, str, object], ...]:
    """Reconstruct and validate the complete event stream by source index."""
    events: List[Tuple[int, str, object]] = [
        (source.event_index, "imu", source)
        for source in fixture.imus.values()
    ]
    events.extend(
        (source.event_index, "lidar", source)
        for source in fixture.lidars.values())
    events.extend(
        (source.event_index, "sync", source)
        for source in fixture.syncs)
    events.sort(key=lambda item: item[0])
    require(
        [item[0] for item in events] == list(range(len(events))),
        "legacy input event identities are incomplete or duplicated",
    )
    return tuple(events)


def _select_lidar(
    source: InputLidar,
    scan_mean: float,
    scan_count: int,
) -> Tuple[float, int, float]:
    """Apply the characterized three-branch legacy scan-time update."""
    points = tuple(
        source.points[index] for index in source.expected_point_indices)
    if len(points) <= 1:
        return scan_mean, scan_count, source.begin_time + scan_mean
    duration = points[-1].curvature / 1000.0
    if duration < 0.5 * scan_mean:
        return scan_mean, scan_count, source.begin_time + scan_mean
    next_count = scan_count + 1
    next_mean = scan_mean + (duration - scan_mean) / next_count
    return next_mean, next_count, source.begin_time + duration


def _consume_group_imus(
    fixture: InputFixture,
    queued_ids: List[str],
    lidar_end_time: float,
) -> Tuple[str, ...]:
    """Consume the exact legacy IMU prefix for one ready measurement group."""
    if not queued_ids:
        return ()
    first_time = fixture.imus[queued_ids[0]].corrected_time
    if first_time >= lidar_end_time:
        return ()
    consumed: List[str] = []
    while queued_ids:
        sample_id = queued_ids[0]
        if fixture.imus[sample_id].corrected_time > lidar_end_time:
            break
        consumed.append(queued_ids.pop(0))
    return tuple(consumed)


def build_action_expectations(
    fixture: InputFixture,
) -> Tuple[LegacyActionExpectation, ...]:
    """Independently derive every normal-domain sync and frontend result.

    The model starts from the required empty legacy queues, replays callback
    events in source order, applies the real three-branch scan-duration rule,
    and consumes only the exact IMU/LiDAR prefixes used by ``sync_packages``.
    It deliberately does not inspect any generated CSV row.
    """
    initial = fixture.initial_frontend
    require(
        not initial.lidar_pending and
        initial.queued_frame_count == 0 and
        initial.queued_point_count == 0 and
        initial.queued_imu_count == 0,
        "legacy expectation model requires empty initial frontend queues",
    )
    lidar_queue: List[str] = []
    imu_queue: List[str] = []
    pending_frame_id = ""
    scan_mean = initial.lidar_mean_scan_time
    scan_count = initial.scan_statistics_count
    pending_end_time = 0.0
    lidar_callbacks = initial.lidar_callback_count
    imu_callbacks = initial.imu_callback_count
    last_lidar_time = (
        initial.last_lidar_time if initial.last_lidar_valid else 0.0)
    last_imu_time = (
        initial.last_corrected_imu_time
        if initial.last_corrected_imu_valid else -1.0)
    first_scan = bool(fixture.initial_coordinator.first_scan)
    expectations: List[LegacyActionExpectation] = []

    for _, kind, source in _ordered_input_events(fixture):
        if kind == "lidar":
            lidar_queue.append(source.frame_id)
            lidar_callbacks += 1
            last_lidar_time = source.begin_time
            continue
        if kind == "imu":
            imu_queue.append(source.sample_id)
            imu_callbacks += 1
            last_imu_time = source.corrected_time
            continue

        selected_frame_id = pending_frame_id
        if not selected_frame_id and lidar_queue and imu_queue:
            selected_frame_id = lidar_queue[0]
            selected = fixture.lidars[selected_frame_id]
            scan_mean, scan_count, pending_end_time = _select_lidar(
                selected, scan_mean, scan_count)
            pending_frame_id = selected_frame_id
        require(
            not pending_frame_id or
            (bool(lidar_queue) and pending_frame_id == lidar_queue[0]),
            "legacy pending LiDAR identity diverged from the queue front",
        )

        ready = bool(
            selected_frame_id and lidar_queue and imu_queue and
            last_imu_time >= pending_end_time
        )
        group_imu_ids: Tuple[str, ...] = ()
        if ready:
            group_imu_ids = _consume_group_imus(
                fixture, imu_queue, pending_end_time)
            require(
                lidar_queue.pop(0) == selected_frame_id,
                "legacy ready LiDAR identity differs from the queue front",
            )
            pending_frame_id = ""

        if not ready:
            action = "not_ready"
        elif first_scan:
            action = "first_scan_continue"
            first_scan = False
        else:
            action = "processor_called"
        require(source.action == action,
                "input sync action differs from independent legacy replay")
        require(not source.output_written or action == "processor_called",
                "input sync expects output without a processor call")

        selected = (
            fixture.lidars[selected_frame_id] if selected_frame_id else None)
        expectation = LegacyActionExpectation(
            sync_index=len(expectations),
            event_index=source.event_index,
            action=action,
            output_written=source.output_written,
            ready=ready,
            lidar_selected=bool(selected_frame_id),
            processor_called=action == "processor_called",
            group_frame_id=selected_frame_id,
            lidar_begin_time=selected.begin_time if selected else 0.0,
            lidar_end_time=pending_end_time if selected else 0.0,
            group_imu_ids=group_imu_ids,
            group_point_count=(
                len(selected.expected_point_indices) if selected else 0),
            lidar_queue_ids=tuple(lidar_queue),
            imu_queue_ids=tuple(imu_queue),
            pending_frame_id=pending_frame_id,
            lidar_mean_scan_time=scan_mean,
            pending_lidar_end_time=pending_end_time,
            scan_statistics_count=scan_count,
            lidar_callback_count=lidar_callbacks,
            imu_callback_count=imu_callbacks,
            last_lidar_time=last_lidar_time,
            last_corrected_imu_time=last_imu_time,
        )
        expectations.append(expectation)
    require(any(item.ready for item in expectations),
            "legacy input contains no independently ready group")
    return tuple(expectations)


def _coordinator_state(
    row: Mapping[str, str],
    prefix: str,
    label: str,
) -> Tuple[int, int, float, int, int, int]:
    """Parse one before/after coordinator state from a step row."""
    return (
        boolean(row[f"{prefix}_first_scan"], label),
        boolean(row[f"{prefix}_first_lidar_valid"], label),
        finite(row[f"{prefix}_first_lidar_time"], label),
        integer(row[f"{prefix}_processor_call_count"], label),
        boolean(row[f"{prefix}_processor_received_group"], label),
        boolean(row[f"{prefix}_fault_latched"], label),
    )


def _same_coordinator(
    left: Sequence[float],
    right: Sequence[float],
) -> bool:
    """Compare coordinator state with tolerance only for the timestamp."""
    return (
        tuple(left[:2]) == tuple(right[:2]) and
        close(left[2], right[2], 1e-12) and
        tuple(left[3:]) == tuple(right[3:])
    )


def validate_steps(
    fixture: InputFixture,
    table: CsvTable,
    expectations: Sequence[LegacyActionExpectation],
) -> Tuple[Mapping[str, str], ...]:
    """Validate each step against replayed sync and coordinator state."""
    require(len(expectations) == len(fixture.syncs),
            f"{table.name}: expectation count differs")
    rows = rows_by_index(table, "sync_index", len(expectations))
    initial = fixture.initial_coordinator
    expected_coordinator = (
        initial.first_scan,
        initial.first_lidar_valid,
        initial.first_lidar_time,
        initial.processor_call_count,
        initial.processor_received_group,
        initial.fault_latched,
    )
    processor_calls = initial.processor_call_count
    for sync_index, (source, expected, row) in enumerate(
            zip(fixture.syncs, expectations, rows)):
        label = f"{table.name} sync {sync_index}"
        require(expected.sync_index == sync_index,
                f"{label}: expectation index differs")
        require(source.event_index == expected.event_index,
                f"{label}: input sync event differs from replay")
        require(integer(row["event_index"], label) == expected.event_index,
                f"{label}: event reference differs")
        event_epoch = integer(row["event_epoch_id"], f"{label} event epoch")
        require(event_epoch == fixture.initial_frontend.epoch,
                f"{label}: event epoch differs")
        require(row["expected_action"] == source.action == expected.action,
                f"{label}: input expected action differs")
        require(row["actual_action"] == expected.action,
                f"{label}: actual action differs")
        expected_output = boolean(row["expected_output_written"], label)
        actual_output = boolean(row["legacy_output_written"], label)
        require(
            expected_output == source.output_written ==
            expected.output_written == actual_output,
                f"{label}: output-written contract differs")
        ready = boolean(row["ready"], label)
        selected = boolean(row["lidar_selected"], label)
        called = boolean(row["processor_called"], label)
        require(ready == expected.ready,
                f"{label}: ready flag differs from replay")
        require(selected == expected.lidar_selected,
                f"{label}: selected flag differs from replay")
        require(called == expected.processor_called,
                f"{label}: processor flag differs from replay")
        group_epoch_valid = boolean(row["group_epoch_valid"], label)
        group_epoch = integer(row["group_epoch_id"], f"{label} group epoch")
        require(group_epoch_valid == expected.ready,
                f"{label}: group epoch validity differs")
        require(group_epoch == (event_epoch if expected.ready else 0),
                f"{label}: group epoch identity differs")
        before = _coordinator_state(row, "before", label)
        after = _coordinator_state(row, "after", label)
        require(_same_coordinator(before, expected_coordinator),
                f"{label}: coordinator before state breaks continuity")
        if expected.action == "not_ready":
            require(not expected.ready and not called and not actual_output,
                    f"{label}: not-ready flags differ")
            require(integer(row["processor_call_index"], label, -1) == -1,
                    f"{label}: not-ready processor index differs")
        elif expected.action == "first_scan_continue":
            require(expected.ready and selected and not called and
                    not actual_output,
                    f"{label}: first-scan flags differ")
            require(integer(row["processor_call_index"], label, -1) == -1,
                    f"{label}: first-scan processor index differs")
        else:
            require(ready and selected and called,
                    f"{label}: processor-called flags differ")
            require(integer(row["processor_call_index"], label)
                    == processor_calls,
                    f"{label}: processor call index differs")
            processor_calls += 1
        expected_after = list(expected_coordinator)
        if expected.action == "first_scan_continue":
            expected_after[0] = 0
            expected_after[1] = 1
            expected_after[2] = expected.lidar_begin_time
        elif expected.action == "processor_called":
            expected_after[3] += 1
            expected_after[4] = 1
        require(_same_coordinator(after, expected_after),
                f"{label}: coordinator action transition differs")
        require(after[5] == initial.fault_latched == 0,
                f"{label}: coordinator fault state differs")
        expected_coordinator = tuple(expected_after)
        require(actual_output <= called,
                f"{label}: output exists without a processor call")
        require(row["group_frame_id"] == expected.group_frame_id,
                f"{label}: group frame reference differs")
        require(close(finite(row["lidar_begin_time"], label),
                      expected.lidar_begin_time, 1e-12),
                f"{label}: group LiDAR begin differs from replay")
        require(close(finite(row["lidar_end_time"], label),
                      expected.lidar_end_time, 1e-12),
                f"{label}: group LiDAR end differs from replay")
        require(integer(row["group_imu_count"], label)
                == len(expected.group_imu_ids),
                f"{label}: group IMU count differs from replay")
        require(integer(row["group_point_count"], label)
                == expected.group_point_count,
                f"{label}: group point count differs from replay")
        require(integer(row["before_processor_call_count"], label)
                == processor_calls - called,
                f"{label}: before processor count differs")
        require(integer(row["after_processor_call_count"], label)
                == processor_calls,
                f"{label}: after processor count differs")
    return rows


def snapshot_reference(
    snapshot_index: int,
    steps: Sequence[Mapping[str, str]],
) -> Tuple[int, int, str]:
    """Return the exact sync/event/stage tuple for one snapshot index."""
    if snapshot_index == 0:
        return -1, -1, "startup"
    step = steps[snapshot_index - 1]
    return (
        snapshot_index - 1,
        integer(step["event_index"], "step event index"),
        "after_action",
    )


def validate_states(
    fixture: InputFixture,
    table: CsvTable,
    steps: Sequence[Mapping[str, str]],
) -> Tuple[Tuple[float, ...], ...]:
    """Validate complete startup/action state snapshots and initial X."""
    rows = rows_by_index(table, "snapshot_index", len(steps) + 1)
    values: List[Tuple[float, ...]] = []
    for snapshot_index, row in enumerate(rows):
        sync_index, event_index, stage = snapshot_reference(
            snapshot_index, steps)
        label = f"{table.name} snapshot {snapshot_index}"
        require(integer(row["sync_index"], label, -1) == sync_index,
                f"{label}: sync reference differs")
        require(integer(row["event_index"], label, -1) == event_index,
                f"{label}: event reference differs")
        require(row["stage"] == stage, f"{label}: stage differs")
        values.append(tuple(finite(row[column], f"{label} {column}")
                            for column in STATE_VALUE_COLUMNS))
    require(all(close(left, right, 1e-9)
                for left, right in zip(values[0], fixture.initial_state)),
            f"{table.name}: startup state differs from input")
    return tuple(values)


def validate_covariances(
    fixture: InputFixture,
    table: CsvTable,
    steps: Sequence[Mapping[str, str]],
) -> Tuple[Tuple[float, ...], ...]:
    """Validate every unique 23x23 covariance snapshot and initial P."""
    expected_snapshots = len(steps) + 1
    require(len(table.rows) == expected_snapshots * 23 * 23,
            f"{table.name}: covariance row count differs")
    snapshots: List[List[float]] = [
        [math.nan] * (23 * 23) for _ in range(expected_snapshots)
    ]
    seen = set()
    for record in table.rows:
        snapshot = integer(record["snapshot_index"], table.name)
        require(snapshot < expected_snapshots,
                f"{table.name}: snapshot index out of range")
        row = integer(record["row"], table.name)
        column = integer(record["column"], table.name)
        require(row < 23 and column < 23,
                f"{table.name}: covariance coordinate out of range")
        key = (snapshot, row, column)
        require(key not in seen, f"{table.name}: duplicate covariance cell")
        seen.add(key)
        sync_index, event_index, stage = snapshot_reference(snapshot, steps)
        require(integer(record["sync_index"], table.name, -1) == sync_index,
                f"{table.name}: covariance sync reference differs")
        require(integer(record["event_index"], table.name, -1) == event_index,
                f"{table.name}: covariance event reference differs")
        require(record["stage"] == stage,
                f"{table.name}: covariance stage differs")
        snapshots[snapshot][row * 23 + column] = finite(
            record["value"], f"{table.name} covariance value")
    initial = tuple(
        fixture.initial_covariance[row] if row == column else 0.0
        for row in range(23) for column in range(23)
    )
    require(tuple(snapshots[0]) == initial,
            f"{table.name}: startup covariance differs from input")
    return tuple(tuple(values) for values in snapshots)


def validate_nonprocessor_actions_unchanged(
    steps: Sequence[Mapping[str, str]],
    states: Sequence[Sequence[float]],
    covariances: Sequence[Sequence[float]],
) -> None:
    """Require every action without a processor call to preserve X and P."""
    first_ready = next(
        index for index, row in enumerate(steps)
        if boolean(row["ready"], "step ready")
    )
    require(steps[first_ready]["actual_action"] == "first_scan_continue",
            "first ready action is not first_scan_continue")
    for index, step in enumerate(steps):
        if boolean(step["processor_called"], "step processor_called"):
            continue
        require(tuple(states[index + 1]) == tuple(states[index]),
                "action without processor call changed EKF state")
        require(
            tuple(covariances[index + 1]) == tuple(covariances[index]),
            "action without processor call changed EKF covariance",
        )


def validate_group_imus(
    fixture: InputFixture,
    table: CsvTable,
    expectations: Sequence[LegacyActionExpectation],
) -> None:
    """Validate grouped IMU rows against exact replayed source prefixes."""
    expected_total = sum(
        len(expected.group_imu_ids) for expected in expectations)
    require(len(table.rows) == expected_total,
            f"{table.name}: total group IMU count differs")
    cursor = 0
    for expected in expectations:
        for group_index, sample_id in enumerate(expected.group_imu_ids):
            row = table.rows[cursor]
            cursor += 1
            label = f"{table.name} row {cursor}"
            require(integer(row["sync_index"], label)
                    == expected.sync_index,
                    f"{label}: sync reference differs")
            require(integer(row["event_index"], label)
                    == expected.event_index,
                    f"{label}: event reference differs")
            require(integer(row["group_imu_index"], label) == group_index,
                    f"{label}: group index differs")
            require(row["sample_id"] == sample_id,
                    f"{label}: sample identity differs from replay")
            source = fixture.imus[sample_id]
            require(source.event_index < expected.event_index,
                    f"{label}: sample occurs after its sync")
            actual = (
                finite(row["corrected_timestamp"], label),
                *(finite(row[column], label)
                  for column in GROUP_IMUS_HEADER[5:]),
            )
            expected_values = (source.corrected_time, *source.values)
            require(all(close(left, right, 1e-12)
                        for left, right in zip(actual, expected_values)),
                    f"{label}: corrected IMU values differ from input")
