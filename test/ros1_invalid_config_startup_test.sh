#!/usr/bin/env bash

set -u

if [[ $# -ne 1 ]]; then
  echo "usage: $0 <fastlio_mapping>" >&2
  exit 2
fi

mapping_executable=$1
test_directory=$(mktemp -d /tmp/fast_lio_invalid_config.XXXXXX)
ros_port=$((22000 + ($$ % 1000)))
export ROS_MASTER_URI="http://127.0.0.1:${ros_port}"
export ROS_HOME="${test_directory}/ros"
mkdir -p "${ROS_HOME}"

roscore_pid=
cleanup() {
  if [[ -n "${roscore_pid}" ]]; then
    kill "${roscore_pid}" 2>/dev/null || true
    wait "${roscore_pid}" 2>/dev/null || true
  fi
  rm -rf "${test_directory}"
}
trap cleanup EXIT

roscore -p "${ros_port}" >"${test_directory}/roscore.log" 2>&1 &
roscore_pid=$!

master_ready=false
for _ in $(seq 1 50); do
  if rosparam list >/dev/null 2>&1; then
    master_ready=true
    break
  fi
  sleep 0.1
done
if [[ "${master_ready}" != true ]]; then
  echo "roscore did not become ready" >&2
  cat "${test_directory}/roscore.log" >&2
  exit 1
fi

rosparam set /preprocess/scan_line 0
timeout 5s "${mapping_executable}" \
  >"${test_directory}/mapping.log" 2>&1
mapping_status=$?

if [[ ${mapping_status} -ne 1 ]]; then
  echo "invalid config exited with ${mapping_status}, expected 1" >&2
  cat "${test_directory}/mapping.log" >&2
  exit 1
fi
if ! grep -Fq \
    "Invalid Mid-360 preprocessing configuration" \
    "${test_directory}/mapping.log"; then
  echo "invalid config did not emit the expected fatal message" >&2
  cat "${test_directory}/mapping.log" >&2
  exit 1
fi
