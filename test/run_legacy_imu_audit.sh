#!/usr/bin/env bash

# Runs the test-only legacy IMU audit under Memcheck when it is available.
# This script is an xUnit child command; it is never installed or sourced.
set -euo pipefail

if [[ $# -ne 1 ]]; then
  echo "usage: $0 <legacy_imu_audit_test>" >&2
  exit 2
fi

audit_executable=$1
audit_log=$(mktemp)
trap 'rm -f "${audit_log}"' EXIT

if ! command -v valgrind >/dev/null 2>&1; then
  "${audit_executable}"
  echo "[SKIP] Valgrind unavailable; use the recorded assignment audit"
  exit 0
fi

set +e
valgrind \
  --quiet \
  --tool=memcheck \
  --track-origins=yes \
  --leak-check=full \
  --show-leak-kinds=definite \
  --errors-for-leak-kinds=definite \
  --error-exitcode=86 \
  --log-file="${audit_log}" \
  "${audit_executable}"
audit_status=$?
set -e

if [[ ${audit_status} -ne 0 ]]; then
  cat "${audit_log}" >&2
  exit "${audit_status}"
fi

if [[ -s "${audit_log}" ]]; then
  cat "${audit_log}" >&2
  echo "Valgrind emitted unexpected diagnostics" >&2
  exit 1
fi

echo "[PASS] legacy IMU Memcheck audit"
