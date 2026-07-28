#!/usr/bin/env bash

# Runs every legacy frontend baseline check through the existing xUnit entry.
# This test-only wrapper is not installed or sourced by production code.
set -euo pipefail

if [[ $# -ne 4 ]]; then
  echo "usage: $0 <characterization_test> <imu_audit_test> <reference_runner> <catkin_package_build_dir>" >&2
  exit 2
fi

characterization_executable=$1
imu_audit_executable=$2
reference_runner_executable=$3
catkin_package_build_directory=$4
script_directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

"${characterization_executable}"
bash "${script_directory}/run_legacy_imu_audit.sh" \
  "${imu_audit_executable}"
bash "${script_directory}/run_legacy_reference_fixture.sh" \
  "${reference_runner_executable}"
python3 -B "${script_directory}/verify_ros1_interface_manifest.py" \
  --build-directory "${catkin_package_build_directory}"
