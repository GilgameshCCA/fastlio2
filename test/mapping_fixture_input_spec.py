"""Complete numeric input specification for the temporary mapping generator.

The module contains data construction only.  It has no filesystem access,
does not execute the reference target, and is deleted with that target in
task 1.5.
"""

from __future__ import annotations

import struct


INPUT_ROWS = (
    ("imu_exact_propagation", "phase2_group", "legacy_motion_nonidentity_extrinsic:frame_6;lidar_end=20.16;proof=exact"),
    ("transform_nonidentity", "state_point", "harness_explicit_nonidentity"),
    ("scan_below_five", "procedural_cloud", "count=4;voxel=0.5"),
    ("scan_equal_five", "procedural_cloud", "count=5;voxel=0.5"),
    ("scan_ordinary", "explicit_cloud", "count=8;voxel=0.5"),
    ("scan_near_capacity", "repeated_point_cloud", "count=79999;point=1.1,2.1,3.1,4"),
    ("tree_sequence", "explicit_points", "count=7;build_query_delete_add"),
    ("local_initialize", "position", "0,0,0"),
    ("local_no_move", "position", "0,0,0"),
    ("local_single_axis", "position", "400,0,0"),
    ("local_multi_axis", "position", "400,400,-400"),
    ("local_round_trip", "positions", "-400,-400,400|0,0,0"),
    ("measurement_neighbor_insufficient", "map_scan", "neighbors=4"),
    ("measurement_distance_reject", "map_scan", "farthest_squared_distance>5"),
    ("measurement_plane_reject", "map_scan", "plane_threshold=0.1"),
    ("measurement_weight_reject", "map_scan", "weight<=0.9"),
    ("measurement_valid_extrinsic_on", "map_scan", "points=3;extrinsic=true"),
    ("measurement_valid_extrinsic_off", "map_scan", "points=3;extrinsic=false"),
    ("iekf_single_call", "filter_update", "maximum_iterations=0"),
    ("iekf_converged", "filter_update", "maximum_iterations=4;limit=1"),
    ("iekf_max_iterations", "filter_update", "maximum_iterations=2;limit=0"),
    ("iekf_no_effective", "filter_update", "maximum_iterations=0;neighbors=4"),
    ("incremental_downsample", "map_insert", "voxel_replacement=true"),
    ("incremental_no_downsample", "map_insert", "voxel_replacement=false"),
    ("map_unbuilt_below_five", "control_flow", "root=null;downsample_count=4"),
    ("map_unbuilt_equal_five", "control_flow", "root=null;downsample_count=5"),
    ("map_unbuilt_build", "control_flow", "root=null;downsample_count=8"),
    ("map_built_below_five", "control_flow", "root=valid;downsample_count=4"),
    ("map_built_success", "control_flow", "root=valid;downsample_count=8"),
)


def float32(value: float) -> float:
    """Round one numeric input exactly as a C++ float literal assignment."""

    return struct.unpack("<f", struct.pack("<f", value))[0]


def point(
    x: float,
    y: float,
    z: float,
    intensity: float = 0.0,
) -> list[float]:
    """Return one point in the fixture's complete field order."""

    return [
        float32(x),
        float32(y),
        float32(z),
        float32(intensity),
        0.0,
        0.0,
        0.0,
        0.0,
    ]


def identity_state() -> dict[str, object]:
    """Return the explicit identity state shared by mapping probes."""

    return {
        "position": [0.0, 0.0, 0.0],
        "rotation_row_major": [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ],
        "velocity": [0.0, 0.0, 0.0],
        "gyro_bias": [0.0, 0.0, 0.0],
        "accel_bias": [0.0, 0.0, 0.0],
        "gravity": [0.0, 0.0, -9.81],
        "extrinsic_translation": [0.0, 0.0, 0.0],
        "extrinsic_rotation_row_major": [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
        ],
    }


def add_local_map_inputs(
    cases: dict[str, object],
    local_points: list[list[float]],
) -> None:
    """Add local-map cases with every required prior position."""

    for case_id, warmup, recorded in (
        ("local_initialize", [], [[0.0, 0.0, 0.0]]),
        ("local_no_move", [[0.0, 0.0, 0.0]], [[0.0, 0.0, 0.0]]),
        ("local_single_axis", [[0.0, 0.0, 0.0]], [[400.0, 0.0, 0.0]]),
        (
            "local_multi_axis",
            [[0.0, 0.0, 0.0], [400.0, 0.0, 0.0]],
            [[400.0, 400.0, -400.0]],
        ),
        (
            "local_round_trip",
            [
                [0.0, 0.0, 0.0],
                [400.0, 0.0, 0.0],
                [400.0, 400.0, -400.0],
            ],
            [[-400.0, -400.0, 400.0], [0.0, 0.0, 0.0]],
        ),
    ):
        cases[case_id] = {
            "initial_points": local_points,
            "cube_length": 1000.0,
            "detection_range": 100.0,
            "warmup_positions": warmup,
            "recorded_positions": recorded,
        }


def add_measurement_inputs(
    cases: dict[str, object],
    plane_map: list[list[float]],
    valid_scan: list[list[float]],
    insufficient_map: list[list[float]],
) -> None:
    """Add direct measurement and IEKF inputs without duplicating algorithms."""

    cases.update(
        {
            "measurement_neighbor_insufficient": {
                "map_points": insufficient_map,
                "scan_points": [point(0.1, 0.1, 0.98, 1.0)],
                "estimate_extrinsic": True,
            },
            "measurement_distance_reject": {
                "map_points": plane_map,
                "scan_points": [point(10.0, 10.0, 10.0, 2.0)],
                "estimate_extrinsic": True,
            },
            "measurement_plane_reject": {
                "map_points": [
                    point(-0.6, -0.5, 0.6),
                    point(0.6, -0.4, 1.5),
                    point(-0.5, 0.6, 1.7),
                    point(0.5, 0.5, 0.5),
                    point(0.0, 0.0, 1.9),
                ],
                "scan_points": [point(0.1, 0.1, 1.0, 3.0)],
                "estimate_extrinsic": True,
            },
            "measurement_weight_reject": {
                "map_points": plane_map,
                "scan_points": [point(0.1, 0.1, 1.5, 4.0)],
                "estimate_extrinsic": True,
            },
            "measurement_valid_extrinsic_on": {
                "map_points": plane_map,
                "scan_points": valid_scan,
                "estimate_extrinsic": True,
            },
            "measurement_valid_extrinsic_off": {
                "map_points": plane_map,
                "scan_points": valid_scan,
                "estimate_extrinsic": False,
            },
        }
    )
    for case_id, iterations, limit, input_id in (
        ("iekf_single_call", 0, 0.0, "measurement_valid_extrinsic_on"),
        ("iekf_converged", 4, 1.0, "measurement_valid_extrinsic_on"),
        ("iekf_max_iterations", 2, 0.0, "measurement_valid_extrinsic_on"),
        ("iekf_no_effective", 0, 1.0, "measurement_neighbor_insufficient"),
    ):
        cases[case_id] = {
            "measurement_input_case": input_id,
            "maximum_iterations": iterations,
            "convergence_limit_all_23": limit,
            "measurement_covariance": 0.001,
            "initial_covariance": {
                "dimension": 23,
                "off_diagonal": 0.0,
                "diagonal_start": 0.01,
                "diagonal_step": 0.0001,
            },
        }


def add_incremental_and_control_inputs(cases: dict[str, object]) -> None:
    """Add both insertion branches and source-level control-flow gates."""

    cases["incremental_downsample"] = {
        "initial_points": [point(2.05, 0.05, 1.05, 31.0)],
        "scan_point": point(2.24, 0.24, 1.24, 32.0),
        "neighbors": [point(2.05, 0.05, 1.05, 31.0)],
        "filter_size_map": 0.5,
        "ekf_initialized": True,
    }
    cases["incremental_no_downsample"] = {
        "initial_points": [point(3.0, 1.0, 2.0, 41.0)],
        "scan_point": point(2.2, 0.1, 1.1, 42.0),
        "neighbors": [point(3.0, 1.0, 2.0, 41.0)],
        "filter_size_map": 0.5,
        "ekf_initialized": True,
    }
    for case_id, root, count in (
        ("map_unbuilt_below_five", "null", 4),
        ("map_unbuilt_equal_five", "null", 5),
        ("map_unbuilt_build", "null", 8),
        ("map_built_below_five", "valid", 4),
        ("map_built_success", "valid", 8),
    ):
        cases[case_id] = {
            "root": root,
            "downsampled_point_count": count,
            "undistorted_cloud_nonempty": True,
        }


def build_inputs(baseline: str) -> dict[str, object]:
    """Build complete reusable numeric inputs without expanding 79999 points."""

    plane_map = [
        point(x, y, 1.0, float32(float32(x) + 2.0 * float32(y)))
        for x in (-0.82, -0.31, 0.07, 0.56, 1.18)
        for y in (-0.73, -0.16, 0.28, 0.91)
    ]
    valid_scan = [
        point(0.11, 0.08, 0.98, 10.0),
        point(-0.27, 0.19, 1.03, 11.0),
        point(0.49, -0.12, 0.96, 12.0),
    ]
    insufficient_map = [
        point(-0.2, -0.2, 1.0),
        point(0.2, -0.2, 1.0),
        point(-0.2, 0.2, 1.0),
        point(0.2, 0.2, 1.0),
    ]
    base_state = identity_state()
    cases: dict[str, object] = {
        "imu_exact_propagation": {
            "source_fixture": "../sensor_frontend/legacy_motion_nonidentity_extrinsic.input.tsv",
            "source_fixture_sha256": "1cef2b669f21ab5c12e79a62af515559b31c10adb653c654ff6c6fd2bd024f33",
            "source_group_frame_id": "frame_6",
            "lidar_end_time_seconds": 20.16,
            "required_processor_end_relation": "exact_equal",
        },
        "transform_nonidentity": {
            "point": point(0.4, -0.2, 1.1, 7.0),
            "state": {
                **base_state,
                "position": [1.0, 2.0, 3.0],
                "rotation_row_major": [
                    0.0, -1.0, 0.0,
                    1.0, 0.0, 0.0,
                    0.0, 0.0, 1.0,
                ],
                "extrinsic_translation": [0.2, -0.3, 0.4],
                "extrinsic_rotation_row_major": [
                    1.0, 0.0, 0.0,
                    0.0, 0.0, -1.0,
                    0.0, 1.0, 0.0,
                ],
            },
        },
        "scan_below_five": {
            "points": [
                point(float(index), 0.1, 0.2, float(index + 1))
                for index in range(4)
            ],
            "metadata_sequence": 101,
        },
        "scan_equal_five": {
            "points": [
                point(float(index), 0.6, 0.7, float(index + 11))
                for index in range(5)
            ],
            "metadata_sequence": 102,
        },
        "scan_ordinary": {
            "points": [
                point(0.05, 0.05, 0.05, 1.0),
                point(0.15, 0.10, 0.20, 3.0),
                point(0.70, 0.60, 0.55, 5.0),
                point(0.80, 0.65, 0.60, 7.0),
                point(-0.70, -0.60, 0.10, 9.0),
                point(1.30, -0.20, 0.40, 11.0),
                point(1.35, -0.10, 0.45, 13.0),
                point(2.10, 0.20, -0.30, 15.0),
            ],
            "metadata_sequence": 103,
        },
        "scan_near_capacity": {
            "generator": "repeat_point",
            "count": 79999,
            "point": point(1.1, 2.1, 3.1, 4.0),
            "metadata_sequence": 104,
        },
        "tree_sequence": {
            "build_points": [
                point(-2.0, 0.0, 1.0, 1.0),
                point(-1.1, 0.2, 1.1, 2.0),
                point(-0.2, -0.1, 1.2, 3.0),
                point(0.4, 0.3, 1.3, 4.0),
                point(1.3, -0.4, 1.4, 5.0),
                point(2.5, 0.5, 1.5, 6.0),
                point(3.7, -0.6, 1.6, 7.0),
            ],
            "query": point(0.1, 0.05, 1.0),
            "neighbors_requested": 5,
            "delete_box_min": [-1.5, -1.0, 0.0],
            "delete_box_max": [0.0, 1.0, 2.0],
            "add_points": [
                point(4.8, 0.7, 1.7, 8.0),
                point(6.2, -0.8, 1.8, 9.0),
            ],
            "downsample_parameter": 0.5,
        },
    }
    local_points = [
        point(-400.0, -400.0, -400.0),
        point(-250.0, 250.0, -250.0),
        point(0.0, 0.0, 0.0),
        point(250.0, -250.0, 250.0),
        point(400.0, 400.0, 400.0),
        point(-400.0, 400.0, 400.0),
        point(400.0, -400.0, -400.0),
    ]
    add_local_map_inputs(cases, local_points)
    add_measurement_inputs(cases, plane_map, valid_scan, insufficient_map)
    add_incremental_and_control_inputs(cases)
    return {
        "schema_version": 1,
        "planning_baseline": baseline,
        "point_fields": [
            "x",
            "y",
            "z",
            "intensity",
            "normal_x",
            "normal_y",
            "normal_z",
            "curvature",
        ],
        "units": {
            "position": "metre",
            "time": "second",
            "rotation": "dimensionless",
            "intensity": "source_field",
        },
        "shared": {
            "identity_state": base_state,
            "scan_voxel_leaf_size": [0.5, 0.5, 0.5],
            "map_voxel_leaf_size": 0.5,
            "nearest_neighbor_count": 5,
            "maximum_neighbor_squared_distance": 5.0,
            "plane_threshold": 0.1,
            "residual_weight_threshold": 0.9,
            "measurement_state": "identity_state",
            "measurement_ekf_initialized": True,
            "measurement_residual_mean_last": 0.05,
            "cloud_metadata": {
                "frame_id": "mapping_reference",
                "height": 1,
                "is_dense": True,
                "stamp_formula": "1000000 + metadata_sequence",
                "sensor_origin": [0.25, -0.5, 0.75, 1.0],
                "sensor_orientation_xyzw_source": [0.1, -0.2, 0.3, 0.9],
                "sensor_orientation_normalized": True,
            },
        },
        "cases": cases,
    }
