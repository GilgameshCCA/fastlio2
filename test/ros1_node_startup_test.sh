#!/usr/bin/env bash

set -u

if [[ $# -ne 1 ]]; then
  echo "usage: $0 <fastlio_mapping>" >&2
  exit 2
fi

mapping_executable=$1
test_directory=$(mktemp -d /tmp/fast_lio_node_startup.XXXXXX)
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

rosparam set /preprocess/scan_line 4
blocked_output="${test_directory}/not-a-directory"
touch "${blocked_output}"
rosparam set /common/output_directory "${blocked_output}"
timeout 5s "${mapping_executable}" \
  >"${test_directory}/mapping.log" 2>&1
mapping_status=$?

if [[ ${mapping_status} -ne 1 ]]; then
  echo "invalid output path exited with ${mapping_status}, expected 1" >&2
  cat "${test_directory}/mapping.log" >&2
  exit 1
fi
if ! grep -Fq \
    "Cannot create FAST-LIO output directory" \
    "${test_directory}/mapping.log"; then
  echo "invalid output path did not emit the expected fatal message" >&2
  cat "${test_directory}/mapping.log" >&2
  exit 1
fi

rosparam delete /common/output_directory
output_directory="${ROS_HOME}/fast_lio"
rosparam set /mapping/extrinsic_T "[0.0, 0.0, 0.0]"
rosparam set /mapping/extrinsic_R \
  "[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]"
rosparam set /runtime_pos_log_enable true
rosparam set /pcd_save/pcd_save_en true

timeout --preserve-status --signal=INT --kill-after=2s 2s \
  "${mapping_executable}" >"${test_directory}/mapping.log" 2>&1
mapping_status=$?

if [[ ${mapping_status} -ne 0 ]]; then
  echo "valid config exited with ${mapping_status}, expected 0" >&2
  cat "${test_directory}/mapping.log" >&2
  exit 1
fi

for expected_path in \
  "${output_directory}/PCD" \
  "${output_directory}/Log/pos_log.txt" \
  "${output_directory}/Log/mat_pre.txt" \
  "${output_directory}/Log/mat_out.txt" \
  "${output_directory}/Log/dbg.txt" \
  "${output_directory}/Log/fast_lio_time_log.csv"; do
  if [[ ! -e "${expected_path}" ]]; then
    echo "valid startup did not create ${expected_path}" >&2
    cat "${test_directory}/mapping.log" >&2
    exit 1
  fi
done

if ! grep -Fq \
    "FAST-LIO output directory: ${output_directory}" \
    "${test_directory}/mapping.log"; then
  echo "valid startup did not report its runtime output directory" >&2
  cat "${test_directory}/mapping.log" >&2
  exit 1
fi
