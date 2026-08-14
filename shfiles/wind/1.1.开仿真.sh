#!/usr/bin/env bash

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
SIMULATION_SCRIPT="${WORKSPACE_DIR}/仿真环境.sh"

if [[ ! -f "${SIMULATION_SCRIPT}" ]]; then
    echo "错误：找不到仿真环境脚本：${SIMULATION_SCRIPT}" >&2
    exit 1
fi

TERMINAL_COMMAND="bash $(printf '%q' "${SIMULATION_SCRIPT}"); exec bash"

gnome-terminal \
    --window \
    --title="仿真环境" \
    --command "bash -lc $(printf '%q' "${TERMINAL_COMMAND}")"
