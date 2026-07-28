"""Public entry point for strict task-1.3 legacy reference validation.

Public interface: ``validate_legacy_outputs(case, input_path,
output_directory)`` validates the exact seven products emitted by
``legacy_reference_fixture_runner``; ``LegacyOutputValidationError`` reports a
rejected fixture. Typical use is
``validate_legacy_outputs(case, input_path, generated_directory)``.

Boundaries: the implementation is split into schema, physical I/O, state,
frontend, and cloud layers. This module only orchestrates them; it must not
duplicate their rules, mutate canonical files, or be imported by production.
"""

from pathlib import Path
from typing import Mapping, Union

from legacy_reference_validation_cloud import (
    validate_behavior,
    validate_clouds,
)
from legacy_reference_validation_io import parse_input, read_csv
from legacy_reference_validation_frontend import validate_frontend
from legacy_reference_validation_schema import (
    CLOUD_METADATA_HEADER,
    EKF_COVARIANCES_HEADER,
    EKF_STATES_HEADER,
    FRONTEND_STATES_HEADER,
    GROUP_IMUS_HEADER,
    POINTS_HEADER,
    STEPS_HEADER,
    LegacyOutputValidationError,
    require,
)
from legacy_reference_validation_state import (
    build_action_expectations,
    validate_covariances,
    validate_group_imus,
    validate_nonprocessor_actions_unchanged,
    validate_states,
    validate_steps,
)

__all__ = ["LegacyOutputValidationError", "validate_legacy_outputs"]


def _case_id(case: Union[str, Mapping[str, object]]) -> str:
    """Extract and validate a filesystem-safe legacy case identifier."""
    value = case if isinstance(case, str) else case.get("id")
    require(isinstance(value, str) and bool(value),
            "case must be an id string or mapping with a nonempty id")
    require(all(byte.islower() or byte.isdigit() or byte == "_"
                for byte in value),
            f"case id is not filesystem-safe: {value}")
    if not isinstance(case, str):
        require(case.get("oracle_kind") == "legacy_equivalence",
                f"{value}: output validator accepts only legacy cases")
    return value


def validate_legacy_outputs(
    case: Union[str, Mapping[str, object]],
    input_path: Path,
    output_directory: Path,
) -> None:
    """Validate all seven runner outputs against their source protocol.

    ``case`` may be the manifest case mapping or its id string. The function
    returns ``None`` only after exact schemas, cross-file references, complete
    X/P snapshots, frontend queues, cloud ranges, and case-specific behavior
    evidence have all passed.
    """
    case_id = _case_id(case)
    fixture = parse_input(Path(input_path))
    require(fixture.case_id == case_id, f"{case_id}: input case id differs")
    output = Path(output_directory)
    steps_table = read_csv(output, case_id, "steps", STEPS_HEADER)
    group_imus = read_csv(
        output, case_id, "group_imus", GROUP_IMUS_HEADER)
    states_table = read_csv(
        output, case_id, "ekf_states", EKF_STATES_HEADER)
    covariance_table = read_csv(
        output, case_id, "ekf_covariances", EKF_COVARIANCES_HEADER)
    points_table = read_csv(output, case_id, "points", POINTS_HEADER)
    metadata_table = read_csv(
        output, case_id, "cloud_metadata", CLOUD_METADATA_HEADER)
    frontend_table = read_csv(
        output, case_id, "frontend_states", FRONTEND_STATES_HEADER)

    expectations = build_action_expectations(fixture)
    steps = validate_steps(fixture, steps_table, expectations)
    states = validate_states(fixture, states_table, steps)
    covariances = validate_covariances(
        fixture, covariance_table, steps)
    validate_nonprocessor_actions_unchanged(steps, states, covariances)
    validate_group_imus(fixture, group_imus, expectations)
    points, metadata = validate_clouds(
        fixture, points_table, metadata_table, steps, expectations)
    validate_frontend(
        fixture, frontend_table, metadata, steps, expectations)
    validate_behavior(case_id, steps, states, covariances, points)
