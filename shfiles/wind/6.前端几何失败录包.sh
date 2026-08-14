#!/usr/bin/env bash

set -u

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
SETUP_FILE="${WORKSPACE_DIR}/devel/setup.bash"
BAG_DIR="${WINDBLADE_BAG_DIR:-${WORKSPACE_DIR}/bags}"

record_front_geometry_failure() {
    if [[ ! -f "${SETUP_FILE}" ]]; then
        echo "错误：找不到工作空间环境文件：${SETUP_FILE}" >&2
        return 1
    fi

    # shellcheck disable=SC1090
    source "${SETUP_FILE}"

    if ! rosnode list >/dev/null 2>&1; then
        echo "错误：无法连接 ROS master。" >&2
        echo "请先启动仿真环境，再点击本录包脚本。" >&2
        return 1
    fi

    mkdir -p "${BAG_DIR}"

    local timestamp
    local output_base
    local params_file
    timestamp="$(date +%Y%m%d_%H%M%S)"
    output_base="${BAG_DIR}/front_geometry_failure_${timestamp}"
    params_file="${output_base}_params.yaml"

    if ! rosparam dump "${params_file}"; then
        echo "错误：ROS 参数保存失败，本次录制已取消。" >&2
        return 1
    fi

    local topics=(
        /clock
        /rosout
        /tf
        /tf_static
        /gazebo/model_states
        /livox/lidar
        /livox/lidar_filtered
        /iris_0/mavros/state
        /iris_0/mavros/local_position/pose
        /iris_0/mavros/vision_odom/odom
        /wtb/odom
        /wtb/current_cloud_world
        /wtb/cloud_without_tower
        /wtb/removed_tower_cloud
        /wtb/occupied_cloud
        /wtb/map_debug_info
        /wtb/tower_profile/status
        /wtb/tower_profile/ready
        /wtb/tower_profile/reference
        /wtb/tower_profile/axis_reference
        /wtb/tower_profile/axis_reference_identity
        /wtb/climb/fsm_state
        /wtb/climb/stop
        /xtdrone/iris_0/cmd_vel_enu
        /wtb/front_geometry_stop
        /wtb/front_geometry_stop/candidate
        /wtb/front_geometry_stop/confirmed
        /wtb/front_geometry_stop/hub
        /wtb/front_geometry_stop/normal
        /rotor_normal
        /rotor_plane_point
        /wtb/blade_inspection/coarse_geometry_ready
        /wtb/blade_inspection/target_pose
        /wtb/blade_inspection/target_identity
        /wtb/blade_inspection/target_ready
        /wtb/blade_inspection/target_reached_id
        /wtb/blade_inspection/phase
        /wtb/blade_inspection/geometry_converged
        /wtb/blade_inspection/geometry_converged_identity
        /wtb/blade_inspection/alignment_complete
        /wtb/blade_inspection/oriented_rotor_normal
        /fermat_hub
        /hub_center
        /blade_direction
        /bri_points
    )

    echo "WINDBLADE 前端几何失败录包"
    echo "Bag 文件：${output_base}.bag"
    echo "参数快照：${params_file}"
    echo "已排除 compressedDepth 等相机传输话题。"
    echo "请保持录制直到复现失败，然后按 Ctrl+C 安全结束。"
    echo

    rosbag record \
        --lz4 \
        --buffsize=1024 \
        --min-space=2G \
        -O "${output_base}" \
        "${topics[@]}"
    local status=$?

    echo
    if [[ -f "${output_base}.bag" ]]; then
        echo "录制完成：${output_base}.bag"
        echo "参数快照：${params_file}"
    elif [[ -f "${output_base}.bag.active" ]]; then
        echo "警告：Bag 尚未完成索引：${output_base}.bag.active" >&2
        echo "请使用 rosbag reindex 修复后再分析。" >&2
    else
        echo "警告：未找到本次输出的 Bag 文件。" >&2
    fi

    return "${status}"
}

launch_recording_terminal() {
    if ! command -v gnome-terminal >/dev/null 2>&1; then
        record_front_geometry_failure
        return $?
    fi

    local script_path
    local script_command
    local terminal_command
    script_path="${SCRIPT_DIR}/$(basename -- "${BASH_SOURCE[0]}")"
    printf -v script_command '%q --record' "${script_path}"
    terminal_command="${script_command}; status=\$?; echo; echo \"[录包脚本已结束，退出码: \${status}]\"; echo \"窗口会保留用于查看输出；关闭窗口或按 Ctrl+D 退出。\"; exec bash"

    exec gnome-terminal \
        --window \
        --title="前端几何失败录包" \
        -- bash -lc "${terminal_command}"
}

if [[ "${1:-}" == "--record" ]]; then
    record_front_geometry_failure
else
    launch_recording_terminal
fi
