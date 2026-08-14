#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAG_PATH="${1:-${ROOT_DIR}/rotor_skeleton_experiment/data/rotor_skeleton_test_60.bag}"
START_TIME="${2:-20}"

source /opt/ros/noetic/setup.bash
if [[ -f "${ROOT_DIR}/devel/setup.bash" ]]; then
  source "${ROOT_DIR}/devel/setup.bash"
fi

OWN_ROSCORE=0
ROSCORE_PID=""
NODE_PID=""
RVIZ_PID=""

cleanup() {
  [[ -n "${NODE_PID}" ]] && kill "${NODE_PID}" 2>/dev/null || true
  [[ -n "${RVIZ_PID}" ]] && kill "${RVIZ_PID}" 2>/dev/null || true
  if [[ "${OWN_ROSCORE}" == 1 && -n "${ROSCORE_PID}" ]]; then
    kill "${ROSCORE_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if ! rosnode list >/dev/null 2>&1; then
  roscore &
  ROSCORE_PID=$!
  OWN_ROSCORE=1
  sleep 2
fi

rosparam set use_sim_time true
python3 "${ROOT_DIR}/rotor_skeleton_experiment/scripts/rotor_skeleton_live.py" \
  --best-profile &
NODE_PID=$!

rviz -d "${ROOT_DIR}/rotor_skeleton_experiment/config/rotor_skeleton_live.rviz" &
RVIZ_PID=$!

sleep 1
rosbag play --clock --start "${START_TIME}" "${BAG_PATH}"
