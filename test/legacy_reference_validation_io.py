"""Strict TSV and CSV readers for legacy reference validation.

Public interface: ``parse_input(path)`` reads one strict TSV protocol;
``read_csv(directory, case, suffix, header)`` reads one exact CSV table; and
``rows_by_index()`` orders a complete indexed table. For example,
``fixture = parse_input(input_path)`` returns an immutable ``InputFixture``.

Boundaries: this test-only module owns physical checks and parsing but does not
decide cross-file behavior. It depends only on the schema leaf; semantic
validators must not route cross-module calls through this I/O layer.
Production code must not import it.
"""

import csv
from pathlib import Path
from typing import Dict, List, Mapping, Sequence, Tuple

from legacy_reference_validation_schema import (
    ALLOWED_ACTIONS,
    CsvTable,
    InputCloudOverride,
    InputFixture,
    InputImu,
    InputLidar,
    InputPoint,
    InputSync,
    InitialCoordinator,
    InitialFrontend,
    InitialProcessor,
    LegacyOutputValidationError,
    STATE_VALUE_COLUMNS,
    boolean,
    finite,
    integer,
    require,
)


def read_lf_text(path: Path, label: str) -> str:
    """Read nonempty strict UTF-8 text with LF endings and a final newline."""
    try:
        data = path.read_bytes()
    except OSError as error:
        raise LegacyOutputValidationError(
            f"cannot read {label} {path}: {error}") from error
    require(bool(data), f"{label} is empty")
    require(b"\r" not in data, f"{label} contains CR bytes")
    require(data.endswith(b"\n"), f"{label} lacks final LF")
    try:
        text = data.decode("utf-8")
    except UnicodeDecodeError as error:
        raise LegacyOutputValidationError(
            f"{label} is not UTF-8: {path}") from error
    require(not text.startswith("\ufeff"), f"{label} contains a BOM")
    require(all(line for line in text.splitlines()), f"{label} has blank rows")
    return text


def read_csv(
    output_directory: Path,
    case_id: str,
    suffix: str,
    header: Sequence[str],
) -> CsvTable:
    """Read one exact-header CSV while rejecting missing or extra columns."""
    name = f"{case_id}_{suffix}.csv"
    text = read_lf_text(output_directory / name, name)
    try:
        records = list(csv.reader(text.splitlines(), strict=True))
    except csv.Error as error:
        raise LegacyOutputValidationError(
            f"{name}: malformed CSV: {error}") from error
    require(records[0] == list(header), f"{name}: header differs")
    require(len(records[0]) == len(set(records[0])),
            f"{name}: duplicate CSV columns")
    rows: List[Mapping[str, str]] = []
    for line_number, record in enumerate(records[1:], 2):
        require(
            len(record) == len(header),
            f"{name}:{line_number}: expected {len(header)} columns, "
            f"got {len(record)}",
        )
        rows.append(dict(zip(header, record)))
    return CsvTable(name, tuple(rows))


def _parse_imu(
    record: Sequence[str],
    event_index: int,
    fixed_offset: float,
    imus: Dict[str, InputImu],
) -> None:
    """Parse and append one uniquely identified IMU protocol event."""
    require(len(record) == 10, "legacy input IMU column count differs")
    sample_id = record[2]
    require(bool(sample_id) and sample_id not in imus,
            f"duplicate or empty IMU id: {sample_id!r}")
    raw_time = finite(record[3], f"{sample_id} raw timestamp")
    values = tuple(finite(token, f"{sample_id} value")
                   for token in record[4:])
    imus[sample_id] = InputImu(
        event_index, sample_id, raw_time - fixed_offset, values)


def _parse_override(
    lines: Sequence[Sequence[str]],
    cursor: int,
    frame_id: str,
) -> Tuple[InputCloudOverride, int]:
    """Parse one cloud override and return it with the next unread line."""
    override = lines[cursor]
    require(len(override) == 15,
            f"{frame_id} cloud override column count differs")
    width = integer(override[4], f"{frame_id} override width")
    height = integer(override[5], f"{frame_id} override height")
    normals: List[Tuple[float, ...]] = []
    for point_index in range(width * height):
        cursor += 1
        require(cursor < len(lines),
                f"{frame_id} point overrides are truncated")
        normal = lines[cursor]
        require(len(normal) == 5 and normal[0] == "point_override",
                f"{frame_id} point override row differs")
        require(integer(normal[1], f"{frame_id} override point index")
                == point_index,
                f"{frame_id} point override indices are not consecutive")
        normals.append(tuple(finite(token, f"{frame_id} override normal")
                             for token in normal[2:5]))
    parsed = InputCloudOverride(
        integer(override[1], f"{frame_id} header sequence"),
        integer(override[2], f"{frame_id} header stamp"),
        override[3],
        width,
        height,
        boolean(override[6], f"{frame_id} is_dense"),
        tuple(finite(token, f"{frame_id} origin")
              for token in override[7:11]),
        tuple(finite(token, f"{frame_id} orientation")
              for token in override[11:15]),
        tuple(normals),
    )
    return parsed, cursor + 1


def _parse_expected_point_indices(
    record: Sequence[str],
    frame_id: str,
    raw_point_count: int,
) -> Tuple[int, ...]:
    """Parse one complete ordered list of expected retained raw point indices."""
    require(
        len(record) >= 3 and record[0] == "expected_preprocessed",
        f"{frame_id} expected_preprocessed record is missing",
    )
    expected_count = integer(
        record[1], f"{frame_id} expected preprocessed count")
    require(expected_count > 0,
            f"{frame_id} expected preprocessed points must be nonempty")
    require(len(record) == expected_count + 2,
            f"{frame_id} expected preprocessed count differs")
    indices = tuple(
        integer(token, f"{frame_id} expected raw point index")
        for token in record[2:]
    )
    require(len(indices) == len(set(indices)),
            f"{frame_id} expected raw point indices are duplicated")
    require(all(0 <= index < raw_point_count for index in indices),
            f"{frame_id} expected raw point index is out of range")
    return indices


def _parse_lidar(
    lines: Sequence[Sequence[str]],
    cursor: int,
    event_index: int,
    lidars: Dict[str, InputLidar],
) -> int:
    """Parse one LiDAR event, its points and optional override."""
    record = lines[cursor]
    require(len(record) == 5, "legacy input LiDAR column count differs")
    frame_id = record[2]
    require(bool(frame_id) and frame_id not in lidars,
            f"duplicate or empty frame id: {frame_id!r}")
    begin_time = finite(record[3], f"{frame_id} timestamp")
    point_count = integer(record[4], f"{frame_id} point count")
    points: List[InputPoint] = []
    for point_index in range(point_count):
        cursor += 1
        require(cursor < len(lines), f"{frame_id} point rows are truncated")
        point = lines[cursor]
        require(len(point) == 9 and point[0] == "point",
                f"{frame_id} point row differs")
        require(integer(point[1], f"{frame_id} point index") == point_index,
                f"{frame_id} point indices are not consecutive")
        xyz = tuple(finite(token, f"{frame_id} point xyz")
                    for token in point[2:5])
        points.append(InputPoint(
            (xyz[0], xyz[1], xyz[2]),
            float(integer(point[5], f"{frame_id} reflectivity")),
            integer(point[8], f"{frame_id} point offset") / 1_000_000.0,
        ))
    require(
        len({point.curvature for point in points}) == len(points),
        f"{frame_id} legacy-equivalence offsets must be unique",
    )
    cursor += 1
    require(cursor < len(lines),
            f"{frame_id} expected preprocessed record is missing")
    expected_point_indices = _parse_expected_point_indices(
        lines[cursor], frame_id, len(points))
    cursor += 1
    cloud_override = None
    if cursor < len(lines) and lines[cursor][0] == "cloud_override":
        cloud_override, cursor = _parse_override(lines, cursor, frame_id)
        require(
            cloud_override.width * cloud_override.height
            == len(expected_point_indices),
            f"{frame_id} override shape differs from expected points",
        )
    lidars[frame_id] = InputLidar(
        event_index,
        frame_id,
        begin_time,
        tuple(points),
        expected_point_indices,
        cloud_override,
    )
    return cursor


def _parse_initial_frontend(record: Sequence[str]) -> InitialFrontend:
    """Parse all 15 logical frontend fields with exact protocol types."""
    require(len(record) == 16 and record[0] == "initial_frontend",
            "initial_frontend must contain exactly 15 fields")
    output = InitialFrontend(
        boolean(record[1], "initial frontend lidar_pending"),
        boolean(record[2], "initial frontend self_sync_established"),
        finite(record[3], "initial frontend self_sync_offset"),
        boolean(record[4], "initial frontend last_lidar_valid"),
        finite(record[5], "initial frontend last_lidar_time"),
        boolean(record[6], "initial frontend last_corrected_imu_valid"),
        finite(record[7], "initial frontend last_corrected_imu_time"),
        finite(record[8], "initial frontend lidar_mean_scan_time"),
        integer(record[9], "initial frontend scan_statistics_count"),
        integer(record[10], "initial frontend epoch"),
        integer(record[11], "initial frontend queued_frame_count"),
        integer(record[12], "initial frontend queued_point_count"),
        integer(record[13], "initial frontend queued_imu_count"),
        integer(record[14], "initial frontend lidar_callback_count"),
        integer(record[15], "initial frontend imu_callback_count"),
    )
    require(
        output.lidar_pending == 0 and
        output.self_sync_established == 0 and
        output.self_sync_offset == 0.0 and
        output.last_lidar_valid == 0 and output.last_lidar_time == 0.0 and
        output.last_corrected_imu_valid == 0 and
        output.last_corrected_imu_time == 0.0 and
        output.epoch == 0 and output.queued_frame_count == 0 and
        output.queued_point_count == 0 and output.queued_imu_count == 0 and
        output.lidar_callback_count == 0 and output.imu_callback_count == 0,
        "initial_frontend is not the representable fresh legacy state",
    )
    require(output.lidar_mean_scan_time >= 0.0,
            "initial frontend mean scan time must be nonnegative")
    return output


def _parse_initial_processor(record: Sequence[str]) -> InitialProcessor:
    """Parse all 20 processor fields and require the canonical fresh object."""
    require(len(record) == 21 and record[0] == "initial_processor",
            "initial_processor must contain exactly 20 fields")
    output = InitialProcessor(
        boolean(record[1], "initial processor fresh"),
        boolean(record[2], "initial processor needs_initialization"),
        integer(record[3], "initial processor initialization_iteration"),
        tuple(finite(token, "initial processor mean acceleration")
              for token in record[4:7]),
        tuple(finite(token, "initial processor mean angular velocity")
              for token in record[7:10]),
        tuple(finite(token, "initial processor last angular velocity")
              for token in record[10:13]),
        tuple(finite(token, "initial processor last scaled acceleration")
              for token in record[13:16]),
        boolean(record[16], "initial processor previous_imu_valid"),
        boolean(record[17], "initial processor previous_lidar_end_valid"),
        integer(record[18], "initial processor pose_count"),
        boolean(record[19], "initial processor first_lidar_valid"),
        finite(record[20], "initial processor first_lidar_time"),
    )
    require(
        output.fresh == 1 and output.needs_initialization == 1 and
        output.initialization_iteration == 1 and
        output.mean_acceleration == (0.0, 0.0, -1.0) and
        output.mean_angular_velocity == (0.0, 0.0, 0.0) and
        output.last_angular_velocity == (0.0, 0.0, 0.0) and
        output.last_scaled_acceleration == (0.0, 0.0, 0.0) and
        output.previous_imu_valid == 0 and
        output.previous_lidar_end_valid == 0 and output.pose_count == 0 and
        output.first_lidar_valid == 0 and output.first_lidar_time == 0.0,
        "initial_processor must describe a fresh canonical legacy object",
    )
    return output


def _parse_initial_coordinator(record: Sequence[str]) -> InitialCoordinator:
    """Parse all six coordinator fields with exact protocol types."""
    require(len(record) == 7 and record[0] == "initial_coordinator",
            "initial_coordinator must contain exactly 6 fields")
    output = InitialCoordinator(
        boolean(record[1], "initial coordinator first_scan"),
        boolean(record[2], "initial coordinator first_lidar_valid"),
        finite(record[3], "initial coordinator first_lidar_time"),
        integer(record[4], "initial coordinator processor_call_count"),
        boolean(record[5], "initial coordinator processor_received_group"),
        boolean(record[6], "initial coordinator fault_latched"),
    )
    require(output == InitialCoordinator(1, 0, 0.0, 0, 0, 0),
            "initial_coordinator must reproduce production startup")
    return output


def parse_input(path: Path) -> InputFixture:
    """Parse the strict runner TSV into identities and initial X/P values."""
    lines = [line.split("\t") for line in
             read_lf_text(path, "legacy input").splitlines()]
    require(len(lines) >= 14, "legacy input is incomplete")
    expected_records = (
        "schema", "case", "preprocess", "time", "capacity", "imu_noise",
        "extrinsic", "process_noise_diagonal", "initial_state",
        "initial_covariance_diagonal", "initial_frontend",
        "initial_processor", "initial_coordinator",
    )
    require(tuple(line[0] for line in lines[:13]) == expected_records,
            "legacy input fixed records differ")
    require(lines[0] == ["schema", "fast_lio_legacy_reference_v1"],
            "legacy input schema differs")
    require(len(lines[1]) == 3 and lines[1][2] == "legacy_equivalence",
            "legacy input case record differs")
    require(len(lines[3]) == 3, "legacy input time record differs")
    self_sync_enabled = boolean(lines[3][1], "self-sync enabled")
    require(self_sync_enabled == 0,
            "validator requires legacy cases with self-sync disabled")
    fixed_offset = finite(lines[3][2], "fixed offset")
    initial_state = tuple(finite(token, "initial state")
                          for token in lines[8][1:])
    initial_covariance = tuple(finite(token, "initial covariance")
                               for token in lines[9][1:])
    require(len(initial_state) == len(STATE_VALUE_COLUMNS),
            "initial state must contain every EKF field")
    require(len(initial_covariance) == 23,
            "initial covariance diagonal must contain 23 values")
    initial_frontend = _parse_initial_frontend(lines[10])
    initial_processor = _parse_initial_processor(lines[11])
    initial_coordinator = _parse_initial_coordinator(lines[12])

    imus: Dict[str, InputImu] = {}
    lidars: Dict[str, InputLidar] = {}
    syncs: List[InputSync] = []
    cursor = 13
    next_event = 0
    while cursor < len(lines) and lines[cursor][0] != "end":
        record = lines[cursor]
        require(record[0] in {"event_imu", "event_lidar", "event_sync"},
                f"legacy input line {cursor + 1}: unexpected record")
        event_index = integer(
            record[1], f"legacy input line {cursor + 1} event index")
        require(event_index == next_event,
                "legacy input event indices are not consecutive")
        next_event += 1
        if record[0] == "event_imu":
            _parse_imu(record, event_index, fixed_offset, imus)
            cursor += 1
        elif record[0] == "event_lidar":
            cursor = _parse_lidar(lines, cursor, event_index, lidars)
        else:
            require(len(record) == 4,
                    "legacy input sync column count differs")
            require(record[2] in ALLOWED_ACTIONS,
                    f"legacy input has invalid action: {record[2]}")
            syncs.append(InputSync(
                event_index, record[2],
                boolean(record[3], "legacy input expected output")))
            cursor += 1
    require(cursor == len(lines) - 1 and lines[cursor] == ["end"],
            "legacy input must end with one exact end record")
    require(bool(syncs), "legacy input contains no sync events")
    require(syncs[-1].event_index == next_event - 1,
            "legacy input final event must be event_sync")
    return InputFixture(
        lines[1][1], self_sync_enabled, fixed_offset,
        initial_state, initial_covariance,
        initial_frontend, initial_processor, initial_coordinator,
        imus, lidars, tuple(syncs))


def rows_by_index(
    table: CsvTable,
    column: str,
    expected_count: int,
) -> Tuple[Mapping[str, str], ...]:
    """Require one row for every consecutive index and return index order."""
    require(len(table.rows) == expected_count,
            f"{table.name}: expected {expected_count} rows")
    rows = sorted(table.rows,
                  key=lambda row: integer(row[column],
                                          f"{table.name} {column}"))
    indices = [integer(row[column], f"{table.name} {column}") for row in rows]
    require(indices == list(range(expected_count)),
            f"{table.name}: {column} values are not consecutive")
    return tuple(rows)
