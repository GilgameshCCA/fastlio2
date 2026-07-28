"""Shared schemas and value types for strict legacy fixture validation.

Public interface: immutable CSV headers and protocol value types plus
``finite()``, ``integer()``, ``boolean()``, ``close()``, and ``require()``.
For example, a validator imports ``InputFixture`` and calls
``require(actual == expected, "field differs")``.

Boundaries: this test-only leaf performs no file I/O and imports no other
validation module, so higher validation layers may depend on it without
cycles. Production code must not import these contracts or use them as a
runtime frontend API.
"""

from dataclasses import dataclass
import math
from typing import Mapping, Optional, Sequence, Tuple


STEPS_HEADER = (
    "sync_index", "event_index", "event_epoch_id",
    "expected_action", "actual_action",
    "expected_output_written", "ready", "lidar_selected", "processor_called",
    "legacy_output_written", "processor_call_index", "group_frame_id",
    "group_epoch_valid", "group_epoch_id",
    "lidar_begin_time", "lidar_end_time", "group_imu_count",
    "group_point_count", "before_first_scan", "before_first_lidar_valid",
    "before_first_lidar_time", "before_processor_call_count",
    "before_processor_received_group", "before_fault_latched",
    "after_first_scan", "after_first_lidar_valid", "after_first_lidar_time",
    "after_processor_call_count", "after_processor_received_group",
    "after_fault_latched",
)
GROUP_IMUS_HEADER = (
    "sync_index", "event_index", "group_imu_index", "sample_id",
    "corrected_timestamp", "acc_x", "acc_y", "acc_z", "gyr_x", "gyr_y",
    "gyr_z",
)
EKF_STATES_HEADER = (
    "snapshot_index", "sync_index", "event_index", "stage",
    "pos_x", "pos_y", "pos_z",
    "rot_r00", "rot_r01", "rot_r02", "rot_r10", "rot_r11", "rot_r12",
    "rot_r20", "rot_r21", "rot_r22",
    "extrinsic_rot_r00", "extrinsic_rot_r01", "extrinsic_rot_r02",
    "extrinsic_rot_r10", "extrinsic_rot_r11", "extrinsic_rot_r12",
    "extrinsic_rot_r20", "extrinsic_rot_r21", "extrinsic_rot_r22",
    "extrinsic_t_x", "extrinsic_t_y", "extrinsic_t_z",
    "vel_x", "vel_y", "vel_z", "bg_x", "bg_y", "bg_z",
    "ba_x", "ba_y", "ba_z", "grav_x", "grav_y", "grav_z",
)
EKF_COVARIANCES_HEADER = (
    "snapshot_index", "sync_index", "event_index", "stage",
    "row", "column", "value",
)
POINTS_HEADER = (
    "snapshot_index", "sync_index", "event_index", "cloud_kind",
    "cloud_scope", "cloud_index", "source_frame_id", "point_index",
    "x", "y", "z", "intensity", "normal_x", "normal_y", "normal_z",
    "curvature",
)
CLOUD_METADATA_HEADER = (
    "snapshot_index", "sync_index", "event_index", "cloud_kind",
    "cloud_scope", "cloud_index", "source_frame_id", "header_sequence",
    "header_stamp", "header_frame_id", "width", "height", "is_dense",
    "origin_x", "origin_y", "origin_z", "origin_w", "orientation_x",
    "orientation_y", "orientation_z", "orientation_w", "point_count",
)
FRONTEND_STATES_HEADER = (
    "snapshot_index", "sync_index", "event_index", "stage", "record_kind",
    "queue_index", "source_id", "epoch_id",
    "lidar_pending", "self_sync_enabled",
    "self_sync_established", "fixed_offset", "self_sync_offset",
    "last_lidar_time", "last_corrected_imu_time", "lidar_mean_scan_time",
    "pending_lidar_end_time", "scan_statistics_count",
    "lidar_callback_count", "imu_callback_count", "queued_frame_count",
    "queued_point_count", "queued_imu_count", "lidar_begin_time",
    "imu_timestamp", "acc_x", "acc_y", "acc_z", "gyr_x", "gyr_y", "gyr_z",
)

STATE_VALUE_COLUMNS = EKF_STATES_HEADER[4:]
POINT_VALUE_COLUMNS = POINTS_HEADER[8:]
ALLOWED_ACTIONS = {"not_ready", "first_scan_continue", "processor_called"}
ALLOWED_CLOUDS = {
    ("input", "group"),
    ("input", "frontend_queue"),
    ("input", "frontend_pending"),
    ("output", "processor"),
}


class LegacyOutputValidationError(RuntimeError):
    """Reports one strict schema, reference, or behavior validation failure."""


@dataclass(frozen=True)
class InputImu:
    """One source IMU event and the values expected after fixed correction."""

    event_index: int
    sample_id: str
    corrected_time: float
    values: Tuple[float, ...]


@dataclass(frozen=True)
class InputPoint:
    """One source Livox point reduced to fields preserved by preprocessing."""

    xyz: Tuple[float, float, float]
    intensity: float
    curvature: float


@dataclass(frozen=True)
class InputCloudOverride:
    """Test-only PCL metadata and per-index normal preservation oracle."""

    header_sequence: int
    header_stamp: int
    header_frame_id: str
    width: int
    height: int
    is_dense: int
    origin: Tuple[float, ...]
    orientation: Tuple[float, ...]
    normals: Tuple[Tuple[float, ...], ...]


@dataclass(frozen=True)
class InputLidar:
    """One source LiDAR event and its explicit preprocessed point identities."""

    event_index: int
    frame_id: str
    begin_time: float
    points: Tuple[InputPoint, ...]
    expected_point_indices: Tuple[int, ...]
    cloud_override: Optional[InputCloudOverride]


@dataclass(frozen=True)
class InputSync:
    """One source poll event and its expected observable behavior."""

    event_index: int
    action: str
    output_written: int


@dataclass(frozen=True)
class InitialFrontend:
    """Logical fresh frontend fields declared by the input protocol."""

    lidar_pending: int
    self_sync_established: int
    self_sync_offset: float
    last_lidar_valid: int
    last_lidar_time: float
    last_corrected_imu_valid: int
    last_corrected_imu_time: float
    lidar_mean_scan_time: float
    scan_statistics_count: int
    epoch: int
    queued_frame_count: int
    queued_point_count: int
    queued_imu_count: int
    lidar_callback_count: int
    imu_callback_count: int


@dataclass(frozen=True)
class InitialProcessor:
    """Canonical fresh legacy processor fields declared by the protocol."""

    fresh: int
    needs_initialization: int
    initialization_iteration: int
    mean_acceleration: Tuple[float, ...]
    mean_angular_velocity: Tuple[float, ...]
    last_angular_velocity: Tuple[float, ...]
    last_scaled_acceleration: Tuple[float, ...]
    previous_imu_valid: int
    previous_lidar_end_valid: int
    pose_count: int
    first_lidar_valid: int
    first_lidar_time: float


@dataclass(frozen=True)
class InitialCoordinator:
    """Logical coordinator state declared before the first sync action."""

    first_scan: int
    first_lidar_valid: int
    first_lidar_time: float
    processor_call_count: int
    processor_received_group: int
    fault_latched: int


@dataclass(frozen=True)
class InputFixture:
    """The subset of the strict TSV protocol needed to validate CSV output."""

    case_id: str
    self_sync_enabled: int
    fixed_offset: float
    initial_state: Tuple[float, ...]
    initial_covariance: Tuple[float, ...]
    initial_frontend: InitialFrontend
    initial_processor: InitialProcessor
    initial_coordinator: InitialCoordinator
    imus: Mapping[str, InputImu]
    lidars: Mapping[str, InputLidar]
    syncs: Tuple[InputSync, ...]


@dataclass(frozen=True)
class LegacyActionExpectation:
    """One sync result independently derived from the ordered input events."""

    sync_index: int
    event_index: int
    action: str
    output_written: int
    ready: bool
    lidar_selected: bool
    processor_called: bool
    group_frame_id: str
    lidar_begin_time: float
    lidar_end_time: float
    group_imu_ids: Tuple[str, ...]
    group_point_count: int
    lidar_queue_ids: Tuple[str, ...]
    imu_queue_ids: Tuple[str, ...]
    pending_frame_id: str
    lidar_mean_scan_time: float
    pending_lidar_end_time: float
    scan_statistics_count: int
    lidar_callback_count: int
    imu_callback_count: int
    last_lidar_time: float
    last_corrected_imu_time: float


@dataclass(frozen=True)
class CsvTable:
    """One fixed-header CSV table represented by exact string-valued rows."""

    name: str
    rows: Tuple[Mapping[str, str], ...]


CloudKey = Tuple[int, int, int, str, str, int, str]


def require(condition: bool, message: str) -> None:
    """Raise the public validation exception when a contract is false."""
    if not condition:
        raise LegacyOutputValidationError(message)


def finite(token: str, label: str) -> float:
    """Parse one required finite decimal token."""
    require(bool(token), f"{label} is empty")
    try:
        value = float(token)
    except ValueError as error:
        raise LegacyOutputValidationError(
            f"{label} is not numeric: {token!r}") from error
    require(math.isfinite(value), f"{label} is NaN or Inf")
    return value


def integer(token: str, label: str, minimum: int = 0) -> int:
    """Parse one required canonical decimal integer with a lower bound."""
    require(bool(token), f"{label} is empty")
    digits = token[1:] if token.startswith("-") else token
    require(bool(digits) and digits.isdigit(), f"{label} is not an integer")
    value = int(token)
    require(token == str(value), f"{label} is not canonical decimal")
    require(value >= minimum, f"{label} is below {minimum}")
    return value


def boolean(token: str, label: str) -> int:
    """Parse one required boolean encoded exactly as zero or one."""
    require(token in {"0", "1"}, f"{label} must be 0 or 1")
    return int(token)


def close(left: float, right: float, tolerance: float = 1e-9) -> bool:
    """Return whether two finite fixture values agree within tolerance."""
    return abs(left - right) <= tolerance


def changed(left: Sequence[float], right: Sequence[float]) -> bool:
    """Return whether two numeric snapshots differ by a nontrivial amount."""
    return any(abs(first - second) > 1e-9
               for first, second in zip(left, right))
