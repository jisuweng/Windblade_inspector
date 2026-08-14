#!/usr/bin/env bash

set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
SETUP_FILE="${WORKSPACE_DIR}/devel/setup.bash"
RUNNER="${WORKSPACE_DIR}/scripts/automation/run_simulation_batch.py"
CONFIG="${WINDBLADE_AUTO_CONFIG:-${WORKSPACE_DIR}/config/auto_simulation.yaml}"

run_batch() {
    if [[ ! -f "${SETUP_FILE}" ]]; then
        echo "错误：找不到工作空间环境文件：${SETUP_FILE}" >&2
        return 1
    fi
    if [[ ! -f "${RUNNER}" ]]; then
        echo "错误：找不到批量仿真脚本：${RUNNER}" >&2
        return 1
    fi

    # shellcheck disable=SC1090
    source "${SETUP_FILE}"

    local command=(python3 "${RUNNER}" --config "${CONFIG}")
    if [[ -n "${WINDBLADE_AUTO_ANGLES:-}" ]]; then
        command+=(--angles "${WINDBLADE_AUTO_ANGLES}")
    fi
    if [[ -n "${WINDBLADE_AUTO_REPEATS:-}" ]]; then
        command+=(--repeats "${WINDBLADE_AUTO_REPEATS}")
    fi
    if [[ -n "${WINDBLADE_AUTO_OUTPUT_ROOT:-}" ]]; then
        command+=(--output-root "${WINDBLADE_AUTO_OUTPUT_ROOT}")
    fi

    echo "WINDBLADE 批量自动仿真"
    echo "配置文件：${CONFIG}"
    echo "可选覆盖：WINDBLADE_AUTO_ANGLES=45,60,75"
    echo "          WINDBLADE_AUTO_REPEATS=1"
    echo
    "${command[@]}"
}

launch_terminal() {
    if ! command -v gnome-terminal >/dev/null 2>&1; then
        run_batch
        return $?
    fi
    local script_path
    local terminal_command
    script_path="${SCRIPT_DIR}/$(basename -- "${BASH_SOURCE[0]}")"
    printf -v terminal_command '%q --run' "${script_path}"
    # Expansion belongs to the child terminal, after the batch command exits.
    # shellcheck disable=SC2016
    terminal_command+='; status=$?; echo; echo "[批量仿真结束，退出码: ${status}]"; echo "窗口会保留用于查看汇总；关闭窗口或按 Ctrl+D 退出。"; exec bash'
    exec gnome-terminal \
        --window \
        --title="WINDBLADE · 批量自动仿真" \
        -- bash -lc "${terminal_command}"
}

if [[ "${1:-}" == "--run" ]]; then
    run_batch
else
    launch_terminal
fi
