# Topic 数据流基线

本文描述 `config/auto_simulation.yaml` 当前完整任务链。标记约定：

- `[S]` sensor data：传感器/飞控观测。
- `[D]` derived data：转换、几何、地图或规划结果。
- `[E]` mission event：状态、ready、complete、fault、握手。
- `[C]` control command：会影响飞行器运动的命令。
- `[V]` debug visualization/status：仅用于显示或诊断。

## 主链路

```text
Gazebo Livox
  └─ [S] /livox/lidar (CustomMsg, raw)
       ├──────────────────────────────────────────────┐
       │                                              │
       │ raw branch                                   │ crop branch
       v                                              v
  wtb_mapping_node                         livox_to_pointcloud2
       ^                                              └─ [D] /livox/lidar_filtered
       │                                                    （裁剪消费者/记录）
       │ [S] /wtb/odom
       │
       ├─ [D] /wtb/current_cloud_world
       │      └─ automatic_tower_profile_filter
       │           ├─ [D] /wtb/cloud_without_tower ───────┐
       │           ├─ [D] tower profile/reference          │
       │           └─ [V] removed cloud/markers/status      │
       │                                                    │
       └─ occupancy update <────────────────────────────────┘
              └─ [D] /wtb/occupied_cloud

/wtb/cloud_without_tower + /wtb/odom + [E] Mission=TOWER_CLIMB
  └─ front_geometry_climb_stop
       ├─ [E] /wtb/climb/stop
       ├─ [E] /wtb/climb/stop_at_position
       ├─ [D] /rotor_normal + /rotor_plane_point
       ├─ [E] /wtb/blade_inspection/coarse_geometry_ready
       └─ [V] candidate/confirmed/hub/normal/status/markers

coarse geometry + /wtb/occupied_cloud + /wtb/odom + stop
  └─ FermatHubOptimizer（停机角估计进程内）
       ├─ [C/D] /wtb/blade_inspection/target_pose
       ├─ [E] target_identity + target_ready
       ├─ [D] /fermat_hub + /hub_center + /blade_direction + /bri_points
       ├─ [E] geometry_converged + alignment_complete
       └─ [V] phase + visualization
             ^
             │ [E] /wtb/blade_inspection/target_reached_id
             │
tower_profile_velocity_climb（Mission FSM owner）
       ├─ [C] /xtdrone/iris_0/cmd_vel_enu（塔筒/Hub 阶段）
       ├─ [E] /wtb/climb/fsm_state
       ├─ [E] /wtb/blade_inspection/current_blade_id
       └─ [E] target_reached_id

converged geometry + tower reference + current blade + cloud + FSM
  └─ blade_bbox_inspection_planner
       ├─ [D] /blade_bbox/state
       ├─ [D] /blade_points
       └─ [V] /blade_bbox + /inspection_paths + status
              │
              v
       blade_control_flight_point_generator
       ^       ├─ [D] /blade_inspection/paths
       │       └─ [V] path_markers
       │
       │ requested_path / active_point / transition_start
       │
       └─ blade_bbox_inspection_flight_controller
              ├─ [D] active_point + active flight/observation points
              ├─ [D/C] /blade_inspection/active_point_pair
              ├─ [E] stage_complete / fault / state / progress
              └─ [V] mission_markers
                       │
                       v
              blade_flight_point_px4_controller
                       ├─ [C] /xtdrone/iris_0/cmd_pose_enu
                       ├─ [E] px4_ready / fault / status
                       └─ [V] target_local
                              │
                              v
                    multirotor_communication
                              └─ [C] /iris_0/mavros/setpoint_raw/local
                                     └─ MAVROS → PX4 OFFBOARD
```

## 位姿与坐标支路

```text
[S] /gazebo/model_states
  └─ get_local_pose.py
       └─ [S] /iris_0/mavros/vision_odom/odom
            └─ initial_pose_frame
                 ├─ [D] /wtb/odom
                 └─ [D] TF: map → iris_0/base_link

[S] /iris_0/mavros/local_position/pose
  ├─ multirotor_communication：hover/自动起飞参考
  └─ blade_flight_point_px4_controller ─┐
                                        ├─ 估计 WTB map → MAVROS local 平移
[D] /wtb/odom ──────────────────────────┘
```

`/wtb/odom` 在当前仿真中源自 Gazebo truth 链，经首次位置平移得到 WTB 任务局部坐标。实机接入时必须提供显式 frame/timestamp 适配，不能只把任意定位 Topic remap 成 `/wtb/odom`。

## 点云分支的精确职责

| Topic | Producer | Consumer | 类别 | 当前职责 |
|---|---|---|---|---|
| `/livox/lidar` | Gazebo Livox plugin | Mapping、裁剪器、bag | `[S]` | 原始点云；Mapping 使用它是刻意设计 |
| `/livox/lidar_filtered` | `livox_to_pointcloud2` | 当前主要用于 readiness/记录及选择性消费者 | `[D]` | FOV/距离裁剪；不取代 raw |
| `/wtb/current_cloud_world` | Mapping | 塔筒 filter、塔筒控制器 | `[D]` | 当前帧转换到 `map` 的世界点云；不直接进入 occupancy |
| `/wtb/cloud_without_tower` | tower filter | occupancy、front geometry、bbox planner、FSM readiness | `[D]` | 剔除塔筒后的当前点云 |
| `/wtb/occupied_cloud` | Mapping occupancy | Fermat | `[D]` | 由 `/wtb/cloud_without_tower` 射线更新得到的占据体素 |
| `/wtb/removed_tower_cloud` | tower filter | RViz/bag | `[V]` | 被剔除的塔筒点 |

## Mission 事件与反馈环

### Hub target 握手环

```text
Fermat target_pose + target_identity + target_ready
  → tower FSM 连续确认相同 identity/几何
  → UAV 到位连续确认
  → target_reached_id 精确回显 seq/stamp/frame_id
  → Fermat 等待“到位后”的新 occupancy revision/stamp
  → 下一次 Fermat 迭代或最终 alignment_complete
```

这是有意的闭环，不是编译/包依赖循环。破坏 target identity 或让旧地图通过门控会改变算法行为。

### 叶片阶段闭环

```text
Mission FSM state
  → generator 映射 requested path
  → executor 发布 active point pair
  → PX4 controller 发布位置目标
  → /wtb/odom 返回实际位置
  → executor 判定段完成
  → stage_complete(seq=blade, frame_id=FSM state, stamp=now)
  → Mission FSM 进入下一阶段
```

`blade_flight_point_px4_controller` 的 `ARRIVED` 只是下层控制状态；Mission 阶段完成由 executor 基于 `/wtb/odom`、速度/yaw/保持条件判断并发布 `stage_complete`。

## Mission 状态到路径/控制的映射

| Mission State | Requested path | Executor role | Motion outlet |
|---|---|---|---|
| `TOWER_CLIMB` | 无 | 禁用 | `cmd_vel_enu` |
| `HUB_ESTIMATION_HOLD` | 无 | 禁用 | `cmd_vel_enu` 零速 HOLD |
| `HUB_ALIGNMENT` | 无 | 禁用 | `cmd_vel_enu` 位置误差转速度 |
| `HUB_DISTANCE_HOLD` | 无 | 禁用 | `cmd_vel_enu` HOLD/纠偏 |
| `BLADE_WAIT_READY` | 无 | 等待 | 塔筒 publisher 已释放，叶片 publisher 尚未创建 |
| `BLADE_BBOX_BUILD` | 无 | 检查 bbox/stability，完成后发事件 | 无活动点 |
| `BLADE_APPROACH` | `approach_blade` | 路径执行 | `cmd_pose_enu` |
| `BLADE_YELLOW` | `yellow` | live rolling path | `cmd_pose_enu` |
| `BLADE_YELLOW_TO_RED` | `transition_yellow_to_red` | frozen bbox path | `cmd_pose_enu` |
| `BLADE_RED` | `red` | frozen bbox path | `cmd_pose_enu` |
| `BLADE_RED_TO_PURPLE` | `transition_red_to_purple` | frozen bbox path | `cmd_pose_enu` |
| `BLADE_PURPLE` | `purple` | frozen bbox path | `cmd_pose_enu` |
| `BLADE_PURPLE_TO_BLUE` | `transition_purple_to_blue` | frozen bbox path | `cmd_pose_enu` |
| `BLADE_BLUE` | `blue` | frozen bbox path | `cmd_pose_enu` |
| `BLADE_RETURN` | `return_to_hub_front` | 返回并完成 blade | `cmd_pose_enu` |
| `INSPECTION_FINISHED` / `INSPECTION_ERROR` | 无 | 禁用 | 不自动落地；外部 runner 负责 AUTO.LAND/异常处理 |

## 控制数据流与最终出口

```text
tower_profile_velocity_climb --[C Twist]--> /xtdrone/iris_0/cmd_vel_enu ┐
                                                                         │
blade_flight_point_px4_controller --[C Pose]--> /cmd_pose_enu ──────────┤
                                                                         v
                                                         target_motion（单槽）
                                                                         │ 30 Hz
                                                                         v
                                                  /mavros/setpoint_raw/local
```

桥还订阅 FLU/ENU 的 position、velocity、acceleration 以及 legacy `/cmd`。除自动起飞 handover 特例外，最终仲裁是 callback 到达顺序，最后一个 callback 覆盖单一 `target_motion`。主链路通过 publisher 生命周期降低并发：塔筒节点先发零速并 unregister，叶片 PX4 节点只在 active blade state 延迟创建 Pose publisher。

## 调试/可视化边界

以下 Topic 不应作为重构后的业务判定依据，除非先建立强类型契约：

- Marker/MarkerArray：`tower_profile/markers`、`front_geometry_stop/markers`、`fermat_hub_visualization`、`/blade_bbox`、`/inspection_paths`、`path_markers`、`mission_markers`。
- String 状态：`tower_profile/status`、`front_geometry_stop`、`blade_inspection/phase`、`blade_inspection/state`、`blade_px4_controller/status`。
- 当前例外：`/blade_inspection/active_point_pair` 虽是 MarkerArray，实际被 PX4 controller 当作控制协议解析，是高耦合接口。

## 当前记录覆盖缺口

`config/auto_simulation.yaml` 已记录 raw/filtered 点云、塔筒、front geometry、Fermat、FSM 和部分 blade 状态，但未记录结构化 `/blade_bbox/state`、`/blade_points`、`/blade_inspection/paths`、`/blade_inspection/active_point_pair`、`/xtdrone/iris_0/cmd_pose_enu`、`/iris_0/mavros/setpoint_raw/local`。另外配置记录 `/blade_px4_controller/fault`，而源码默认实际发布 `/wtb/blade_inspection/fault`。这些属于回归可观测性缺口，详见 findings；本阶段不修改配置。

