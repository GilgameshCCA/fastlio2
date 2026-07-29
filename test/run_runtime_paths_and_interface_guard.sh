#!/usr/bin/env bash

# Runs the runtime-path binary and final ROS 1 interface guard as one xUnit case.
set -euo pipefail

if [[ $# -ne 2 ]]; then
  echo "usage: $0 <runtime_paths_test> <catkin_devel_setup>" >&2
  exit 2
fi

runtime_paths_test=$1
catkin_devel_setup=$2
script_directory=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)

"${runtime_paths_test}"
# rosmsg needs the generated Pose6D artifacts from this exact Catkin build.
set +u
source "${catkin_devel_setup}"
set -u
python3 -B "${script_directory}/verify_ros1_interface_manifest.py" \
  --build-directory "${PWD}"
