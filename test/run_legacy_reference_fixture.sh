#!/usr/bin/env bash

# Verifies task-1.3 reference fixtures, including Memcheck when available.
# This test-only xUnit child command never modifies canonical fixture files.
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "usage: $0 <legacy_reference_fixture_runner>" >&2
  exit 2
fi

runner_executable=$1
script_directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
manifest_path="${script_directory}/data/sensor_frontend/case_manifest.json"
generator_path="${script_directory}/generate_legacy_reference_fixtures.py"
generator_arguments=(
  --mode verify
  --manifest "${manifest_path}"
  --runner "${runner_executable}"
)

if [[ "${FAST_LIO_SKIP_MEMCHECK:-0}" == "1" ]]; then
  python3 -B "${generator_path}" "${generator_arguments[@]}"
  echo "[SKIP] task-1.3 Memcheck disabled by FAST_LIO_SKIP_MEMCHECK"
  exit 0
fi

if ! command -v valgrind >/dev/null 2>&1; then
  python3 -B "${generator_path}" "${generator_arguments[@]}"
  echo "[SKIP] Valgrind unavailable; task-1.2 assignment audit remains applicable"
  exit 0
fi

python3 -B "${generator_path}" "${generator_arguments[@]}" --memcheck
