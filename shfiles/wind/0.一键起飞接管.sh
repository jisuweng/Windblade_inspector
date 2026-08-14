#!/usr/bin/env bash
# Dedicated Windblade entry point for the one-button PX4 takeoff -> OFFBOARD handover.
# The state machine itself lives in multirotor_communication.py so that only one
# process publishes /mavros/setpoint_raw/local.

set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
SETUP_FILE="${WORKSPACE_DIR}/devel/setup.bash"
VEHICLE_NAME="${WINDBLADE_VEHICLE_NAME:-iris_0}"
TAKEOFF_HEIGHT="${WINDBLADE_TAKEOFF_HEIGHT:-2.0}"
COMMAND_TOPIC="/xtdrone/${VEHICLE_NAME}/auto_takeoff_offboard"

run_handover_request() {
    if [[ ! -f "${SETUP_FILE}" ]]; then
        echo "错误：找不到工作空间环境文件：${SETUP_FILE}" >&2
        return 1
    fi

    # shellcheck disable=SC1090
    source "${SETUP_FILE}"

    if ! rosnode list >/dev/null 2>&1; then
        echo "错误：无法连接 ROS master。请先启动仿真环境和‘开真值’通信节点。" >&2
        return 1
    fi

    if ! awk -v height="${TAKEOFF_HEIGHT}" 'BEGIN { exit !(height > 0 && height <= 100) }'; then
        echo "错误：WINDBLADE_TAKEOFF_HEIGHT 必须在 0 到 100 米之间，当前值：${TAKEOFF_HEIGHT}" >&2
        return 1
    fi

    local subscriber_count
    subscriber_count="$(rostopic info "${COMMAND_TOPIC}" 2>/dev/null | awk '
        /^Subscribers:/ { reading = 1; next }
        reading && /^[[:space:]]*\*/ { count += 1 }
        END { print count + 0 }
    ')"
    if [[ "${subscriber_count}" -lt 1 ]]; then
        echo "错误：未发现一键起飞通信节点订阅 ${COMMAND_TOPIC}" >&2
        echo "请先点击‘开真值’，确认 multirotor_communication.py 正在运行。" >&2
        return 1
    fi

    echo "WINDBLADE 一键起飞接管"
    echo "目标高度：${TAKEOFF_HEIGHT} m"
    echo "控制链路：QGC 同款 MAV_CMD_NAV_TAKEOFF -> 高度稳定 -> OFFBOARD 保持"
    echo "状态话题：${COMMAND_TOPIC}/status"
    echo

    # -1 waits for a subscriber connection and sends exactly one request. The
    # communication node performs all later state transitions asynchronously.
    rostopic pub -1 "${COMMAND_TOPIC}" std_msgs/Float32 "{data: ${TAKEOFF_HEIGHT}}"
}

if [[ "${1:-}" != "--run" ]]; then
    if command -v gnome-terminal >/dev/null 2>&1; then
        # Build the child-terminal command below; status expansion must happen there.
        SCRIPT_ESCAPED="$(printf '%q' "${BASH_SOURCE[0]}")"
        TERMINAL_COMMAND="bash ${SCRIPT_ESCAPED} --run; "
        TERMINAL_COMMAND+='status=$?; echo; echo "[请求脚本已结束，退出码: ${status}]"; echo "飞行状态请查看 ROS 日志或 status 话题。"; exec bash'
        gnome-terminal \
            --window \
            --title="WINDBLADE · 一键起飞接管" \
            --command "bash -lc $(printf '%q' "${TERMINAL_COMMAND}")"
        exit $?
    fi
fi

run_handover_request
