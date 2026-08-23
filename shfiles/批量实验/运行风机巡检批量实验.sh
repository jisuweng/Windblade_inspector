#!/usr/bin/env bash

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
SETUP_FILE="${WORKSPACE_DIR}/devel/setup.bash"
CONFIG_FILE="${WORKSPACE_DIR}/config/auto_simulation_wind_turbine_2_inspection.yaml"
RUNNER="${WORKSPACE_DIR}/scripts/automation/run_simulation_batch.py"

if [[ ! -f "${SETUP_FILE}" ]]; then
    echo "错误：找不到工作空间环境文件：${SETUP_FILE}" >&2
    exit 1
fi
if [[ ! -f "${CONFIG_FILE}" ]]; then
    echo "错误：找不到批量实验配置：${CONFIG_FILE}" >&2
    exit 1
fi
if [[ ! -f "${RUNNER}" ]]; then
    echo "错误：找不到批量执行脚本：${RUNNER}" >&2
    exit 1
fi

# shellcheck disable=SC1090
source "${SETUP_FILE}"
cd "${WORKSPACE_DIR}"

OUTPUT_ROOT="${WORKSPACE_DIR}/experiment_results/叶片巡检批量实验/批次_$(date +%Y%m%d_%H%M%S)"

echo "开始风机巡检批量实验"
echo "配置：${CONFIG_FILE}"
echo "输出：${OUTPUT_ROOT}"
echo

exec python3 -u "${RUNNER}" \
    --config "${CONFIG_FILE}" \
    --output-root "${OUTPUT_ROOT}"
