# Architecture V1 — FROZEN

## 1. 冻结状态

- Accepted production HEAD：`19d0c0fd448fbb52d9356a49905565fcb96aed1e`。
- Final E2E：**PASS**；生产验收为 **45 degrees，repeats = 1**。
- 已验收流程：`Tower → STOP → Hub → Blade1 → Blade2 → Blade3 → Finish`。
- 终态：`INSPECTION_FINISHED / FINISHED`（扁平状态 / Mission 状态）。

本文是当前 C++ 生产架构的唯一 V1 总览。验收结论沿用已完成的生产验收，冻结不重新运行仿真，也不代表实机验收。`docs/topic_flow.md`、`runtime_contract.md`、`mission_fsm_contract.md`、`control_authority_audit.md` 是旧重构基线，其中 Python owner 描述不能作为 V1 生产定义。

核对依据为当前 `src/wtb_{interfaces,perception,planning,control,bringup}` 的消息、头文件、C++ 节点和 launch，以及两份自动化配置。下述入口差异属于当前快照事实，不改变已完成的自动化 E2E 验收结论。

## 2. 包与模块职责

| 包 | 职责与关键生产组件 | 不拥有的职责 |
|---|---|---|
| `wtb_interfaces` | `MissionStatus`、`SafetyStatus`、`ControlHealth`、`BladeBBox`、`InspectionPoint`、`InspectionPath`、`InspectionPathArray`、`ActivePointPair` 消息契约 | 算法、状态转移、飞行命令 |
| `wtb_perception` | `TowerProfilePipeline`（估计、跟踪、滤波）、`FrontGeometryDetector`、`HubRefineManager` / `HubRefineFsm` / `FermatRefiner`、`BladeRestAngleEstimator`、`BladeBBoxTracker`、`BladeGeometry`；ROS 节点负责输入输出适配 | Mission 总任务推进、巡检路径执行、飞行命令 |
| `wtb_planning` | `BladePathPlanner` 生成和发布路径快照；`BladeExecutor` 拥有逻辑点执行、到达判定、连续性与阶段完成；ROS adapter 转换消息 | 感知几何估计、Mission 下一阶段决策、车辆命令 |
| `wtb_control` | `MissionFsm` 总任务；`ControlManager` 选择控制参考；`TowerController` / `HubController` / `BladeController`；`CommandLimiter`；`ControllerNode` 唯一正式巡检命令出口；被动 `SafetyMonitor` | HubRefine 内部搜索阶段、路径生成、仿真真值生成 |
| `wtb_bringup` | sim / real / shared runtime 的 launch 组合，复用子系统配置 | 算法、业务状态、命令仲裁；不拥有自动化 runner 生命周期 |
| `wtb_pointcloud_mapping` | `initial_pose_frame_node` 生成任务局部 odom；`wtb_mapping_node` 世界点云转换和占据更新 | 塔筒识别、巡检规划、控制 |
| `livox_to_pointcloud2` | `livox_to_pointcloud2` 节点裁剪 Livox 数据，当前输出仍为 `livox_laser_simulation/CustomMsg` | 定位、占据地图、任务控制 |
| `px4` / `gazebo_ros` / `mavros` / `livox_laser_simulation` | 飞行器与传感器仿真、PX4 SITL、飞控通信 | WTB Mission、感知与巡检路径决策 |

`BladeGeometry` 是 C++ 几何数据结构及相关纯函数，不是独立 ROS 节点；正式传输为 `wtb_interfaces/BladeBBox`。

## 3. 生产数据流

以下表示完整自动化生产链；统一 launch 的实际组成见第 8 节。

```text
Gazebo / Livox / PX4-MAVROS
  ├─ get_local_pose.py → vision_odom → initial_pose_frame_node → /wtb/odom
  └─ /livox/lidar ─┬→ livox_to_pointcloud2 → /livox/lidar_filtered
                   └→ wtb_mapping_node + /wtb/odom
                        → /wtb/current_cloud_world
                        → TowerProfilePipeline / tower_profile_node
                             ├→ tower reference → ControlManager → TowerController
                             └→ /wtb/cloud_without_tower
                                  ├→ Mapping occupancy → /wtb/occupied_cloud ─┐
                                  └→ FrontGeometryDetector                   │
                                       → STOP + coarse geometry             │
                                       → HubRefineManager ←─────────────────┘
                                            → HubRefineFsm → FermatRefiner
                                            ├→ Hub target → ControlManager → HubController
                                            └→ refined Hub / blade directions / convergence
                                                 → BladeRestAngleEstimator
                                                 → BladeBBoxTracker (+ cloud / odom / Mission)
                                                 → BladeGeometry / BladeBBox + /blade_points
                                                 → BladePathPlanner
                                                 → InspectionPathArray
                                                 → BladeExecutor (+ MissionStatus / odom)
                                                 → ActivePointPair
                                                 → ControlManager → BladeController

MissionFsm → MissionStatus → ControlManager 选择 Tower / Hub / Blade / HOLD
  → 所选 Controller 产生 ControlReference
  → ControllerNode 调用 CommandLimiter
  → ControllerNode: /xtdrone/iris_0/cmd_vel_enu (Twist)
  → multirotor_communication.py: /iris_0/mavros/setpoint_raw/local
  → MAVROS → PX4

ControllerNode target_reached_id → HubRefineManager + MissionFsm
BladeExecutor active_point / executed_point → BladePathPlanner
BladeExecutor stage_complete → MissionFsm
MissionStatus + odom / 分阶段 cloud / control health / target → SafetyMonitor
  → SafetyStatus（被动观测输出）
```

原始和裁剪点云分支同时存在。Mapping 当前读 `/livox/lidar`；占据栅格只用 `/wtb/cloud_without_tower` 更新。不能把原始世界点云和去塔点云的用途合并。仿真 `/wtb/odom` 经首次位置平移形成 `map` 任务坐标；实机需满足当前定位输入与 frame/time 契约。

## 4. Mission 与状态所有权

| 状态 owner | 拥有的状态 | 转移与 reset 权限 | 只观察或提交输入者 |
|---|---|---|---|
| `MissionFsm`，由 `InspectionMissionFsmNode` 持有 | `MissionState`、任务层 `HubState`、`BladeState`、`BladeSegment`、当前 blade、fault、epoch / entry time | 节点汇集事件/context，FSM 自己推进；节点构造时调用 `reset`，没有对外 Mission reset 服务 | 感知、Planner、Executor、Control、Safety 观察状态；完成/ACK/故障只是输入，不可直接写 Mission |
| `HubRefineManager` | 精化会话、地图 revision、搜索输入、活动 target identity、ACK、结果与任务 status | manager 调用内部 FSM 并执行其动作；私有 `resetSession` 根据 FSM 输出清理算法和会话 | `HubRefineNode` 适配传感器、STOP、coarse-ready 和 ACK；Mission 观察几何/完成握手 |
| `HubRefineFsm` | `FermatPhase`、迭代/失败计数、阶段与会话时间、新地图门控 | manager 调用 `update`，FSM 私有 `transit` / `fail`；FSM 的 reset API 不暴露为 Mission 或 ROS reset 服务 | manager 读取 snapshot；`FermatRefiner` 提供搜索结果，不决定任务阶段 |
| `BladeExecutor`，由 `BladeExecutorNode` 持有 | `ExecutionState`、当前逻辑点、已完成前缀、桥接/到达保持、快照顺序、局部 fault、阶段完成去重 | `updateAuthority` 接受新 Mission authority 时清理执行状态；`step` / 路径更新推进局部状态；本地 reset API，无 ROS reset 服务 | Mission 授权并消费 stage_complete；Planner 消费 ACTIVE / EXECUTED；Control 消费点对，不认定阶段完成 |
| `ControlManager`，由 `ControllerNode` 持有 | Mission authority 镜像、epoch、`PREPARE_HOLD` / `ACTIVE`、参考选择及三个 controller | 已接受的 Mission authority 触发切换，manager reset controllers / limiter；节点还管理车辆 readiness、发布与 watchdog 的本地保护 | Mission、Safety 观察 reference epoch / health；controller 不推进 Mission |

层次关系为：

```text
Mission HUB_PROCESS
  → HubRefineManager（独立 hub_refine_node 内的任务管理）
    → HubRefineFsm（内部 FermatPhase）
      → FermatRefiner（数值搜索，由 Manager 按 FSM 动作调用）
```

这不是 Mission 对 manager 的直接 C++ 调用：当前跨进程连接使用 STOP、coarse geometry、target ACK、convergence / alignment topics。`MissionFsm` 自己的 `HubState` 表达任务级等待、对齐与完成，不拥有 `WAIT_NEW_OCCUPANCY_MAP`、`SEARCHING_BRI` 等内部精化阶段。

`BladePathPlanner` 拥有规划缓存、已发布快照和 execution commit frontier；它不拥有实际完成判定。**ACTIVE != EXECUTED**：只有 `/blade_inspection/executed_point` 推进实际执行历史；ACTIVE 可以锁定连续性，不能代表完成。快照在 authority 内按序号排序，时间戳不替代发布顺序；已完成前缀身份和重连距离约束必须保留。终态 `FINISHED` 不等于已落地/disarm，自动化 runner 管理后续降落。

## 5. 控制权

Mission 决定做什么；Control 决定如何执行当前参考。`wtb_control/controller_node` 是 WTB 巡检层唯一正式飞行命令发布者，所有 Tower / Hub / Blade 阶段都使用同一 `Twist` 出口。

`TowerController`、`HubController`、`BladeController` 返回进程内 `ControlReference`；它不是 ROS message/topic。`ControlManager` 根据已接受的 Mission authority 选择 controller 或 HOLD。`ControllerNode` 将参考交给 `CommandLimiter` 做共享速度、加速度、yaw 与坐标输出限制后发布。Node 保留车辆 readiness、服务客户端和 watchdog；配置当前 `auto_offboard=false`、`auto_arm=false`。

感知发布几何/目标，规划发布路径/活动参考，两者都不直接发车辆命令。Marker / MarkerArray 仅可视化，不是正式控制输入。下游 `multirotor_communication.py` 将命令转为 MAVROS `PositionTarget`，并拥有自动起飞/OFFBOARD 交接；它是必要飞控桥，不是第二套巡检算法 authority。“一个发布者”限定于巡检命令出口，不否认桥的下游 setpoint 发布。

## 6. 主要正式 topic 契约

以下均为当前生产默认值；省略 debug/Marker 清单。表中 Mission、Control、Safety 分别指 `inspection_mission_fsm_node`、`controller_node`、`safety_node`，其余使用可执行文件名。

| Topic | ROS message type | 发布者 / owner | 主要订阅者 | 语义 |
|---|---|---|---|---|
| `/wtb/mission/status` | `wtb_interfaces/MissionStatus` | Mission | Control、Safety、Planner、Executor | typed authority、epoch、进入时间、任务子状态、blade / fault |
| `/wtb/climb/fsm_state` | `std_msgs/String` | Mission | front_geometry_node、blade_bbox_node、Planner | 同一 owner 的扁平状态投影；当前部分感知仍消费它 |
| `/wtb/blade_inspection/current_blade_id` | `std_msgs/Int32` | Mission | blade_bbox_node、Planner | 当前任务叶片编号 |
| `/wtb/safety/status` | `wtb_interfaces/SafetyStatus` | Safety | 外部观测；当前 Mission/Control 不订阅 | level、reason_mask、detail |
| `/wtb/control/health` | `wtb_interfaces/ControlHealth` | Control | Safety | 周期 header、ready、mavros_connected、offboard |
| `/wtb/odom` | `nav_msgs/Odometry` | initial_pose_frame_node | Mapping、感知、Mission、Control、Executor、Safety | 任务局部位姿与速度 |
| `/wtb/current_cloud_world` | `sensor_msgs/PointCloud2` | wtb_mapping_node | tower_profile_node、Control、Safety | 当前世界点云 |
| `/wtb/cloud_without_tower` | `sensor_msgs/PointCloud2` | tower_profile_node | Mapping、FrontGeometry、BBox、Mission、Safety | 去塔当前点云 |
| `/wtb/occupied_cloud` | `sensor_msgs/PointCloud2` | wtb_mapping_node | hub_refine_node、Safety | 占据点云及精化新地图输入 |
| `/wtb/tower_profile/ready` | `std_msgs/Bool` | tower_profile_node | blade_rest_angle_node | 塔模型可用 |
| `/wtb/tower_profile/reference` | `geometry_msgs/PointStamped` | tower_profile_node | Control | x/y 塔心，z 承载当前高度半径 |
| `/wtb/tower_profile/axis_reference` | `geometry_msgs/PointStamped` | tower_profile_node | blade_rest_angle_node、blade_bbox_node | 塔轴参考 |
| `/wtb/tower_profile/axis_reference_identity` | `std_msgs/Header` | tower_profile_node | blade_rest_angle_node | 塔参考 generation / stamp / frame 身份 |
| `/wtb/climb/stop` | `std_msgs/Bool` | front_geometry_node | Mission、hub_refine_node | STOP 锁存交接 |
| `/wtb/climb/stop_at_position` | `std_msgs/Bool` | front_geometry_node | tower_profile_node | 停机位置事件 |
| `/wtb/front_geometry_stop/hub` | `geometry_msgs/PointStamped` | front_geometry_node | tower_profile_node | 前方 hub 观测 |
| `/rotor_normal` | `geometry_msgs/Vector3Stamped` | front_geometry_node | hub_refine_node | coarse 转子法向 |
| `/rotor_plane_point` | `geometry_msgs/PointStamped` | front_geometry_node | hub_refine_node | coarse 平面点 |
| `/wtb/blade_inspection/coarse_geometry_ready` | `std_msgs/Bool` | front_geometry_node | hub_refine_node | coarse 几何交接 |
| `/hub_center`、`/fermat_hub` | `geometry_msgs/PointStamped` | hub_refine_node | 前者：rest-angle、BBox、Mission；后者：外部观测 | 精化 hub |
| `/blade_direction`、`/bri_points` | `geometry_msgs/PoseArray` | hub_refine_node | BBox、Mission；direction 另供 rest-angle | 叶片方向与 BRI 几何 |
| `/wtb/blade_inspection/oriented_rotor_normal` | `geometry_msgs/Vector3Stamped` | hub_refine_node | rest-angle、BBox、Mission | 定向转子法向 |
| `/wtb/blade_inspection/target_pose` | `geometry_msgs/PoseStamped` | hub_refine_node | Control | Hub 参考目标，不是车辆命令 |
| `/wtb/blade_inspection/target_identity` | `std_msgs/Header` | hub_refine_node | Control、Mission | 不可变 target seq / stamp / frame |
| `/wtb/blade_inspection/target_ready` | `std_msgs/Bool` | hub_refine_node | Control | 当前目标可用 |
| `/wtb/blade_inspection/target_reached_id` | `std_msgs/Header` | Control | hub_refine_node、Mission | 到位 ACK，精确回显目标身份 |
| `/wtb/blade_inspection/geometry_converged` | `std_msgs/Bool` | hub_refine_node | rest-angle、Mission | 几何收敛，尚不等于最终对齐完成 |
| `/wtb/blade_inspection/geometry_converged_identity` | `std_msgs/Header` | hub_refine_node | rest-angle | 收敛身份 |
| `/wtb/blade_inspection/alignment_complete` | `std_msgs/Bool` | hub_refine_node | Mission | 最终目标 ACK 后完成 |
| `/blade_id` | `std_msgs/String` | blade_rest_angle_node | BBox、Mission | 几何叶片识别结果，区别于任务 current_blade_id |
| `/rest_angle` | `std_msgs/Float32MultiArray` | blade_rest_angle_node | BBox、Mission | 三叶片静止角，单位度 |
| `/wtb/blade_inspection/rotor_rest_angle` | `std_msgs/Float32` | blade_rest_angle_node | 外部观测 | 转子静止角 |
| `/blade_bbox/state` | `wtb_interfaces/BladeBBox` | blade_bbox_node | Planner | 有效性、稳定/冻结状态及几何 |
| `/blade_points` | `sensor_msgs/PointCloud2` | blade_bbox_node | Planner | 叶片点云 |
| `/blade_inspection/paths` | `wtb_interfaces/InspectionPathArray` | blade_path_planner_node | blade_executor_node | 已发布路径快照、序号、finalized |
| `/blade_inspection/active_point` | `wtb_interfaces/InspectionPoint` | blade_executor_node | Planner、BBox | 当前逻辑点反馈 |
| `/blade_inspection/executed_point` | `wtb_interfaces/InspectionPoint` | blade_executor_node | Planner | 已执行逻辑点反馈 |
| `/wtb/blade_inspection/active_point_pair` | `wtb_interfaces/ActivePointPair` | blade_executor_node | Control、Safety | flight_point 与 observation_point，共用 frame/time |
| `/blade_inspection/active_speed` | `std_msgs/Float32` | blade_executor_node | Control | 当前点执行速度参考 |
| `/wtb/blade_inspection/stage_complete` | `std_msgs/Header` | blade_executor_node | Mission | seq=blade，frame_id=扁平阶段名，stamp=完成时间 |
| `/wtb/control/reference_valid` | `std_msgs/Bool` | Control | Safety | 当前控制参考有效性 |
| `/wtb/control/reference_epoch` | `std_msgs/Header` | Control | Mission、Safety | 当前参考 authority：seq=epoch，frame_id=状态名 |
| `/wtb/blade_inspection/px4_ready` | `std_msgs/Bool` | Control | Mission | 车辆控制 readiness |
| `/wtb/blade_inspection/fault` | `std_msgs/String` | Control | Mission | 控制故障事件；Executor 局部 fault 当前记录日志，不能假设其也发布此 topic |
| `/xtdrone/iris_0/cmd_vel_enu` | `geometry_msgs/Twist` | Control | multirotor_communication.py | 唯一正式巡检运动命令 |
| `/iris_0/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | multirotor_communication.py | MAVROS | 桥输出至 PX4 |

Header 的业务 frame_id（stage / reference epoch）不能当几何坐标系使用。stage_complete 由 Mission 校验叶片、阶段及事件时间；Control 的到位反馈不替代 Executor 的完成事件。`/wtb/control/status` 是 `std_msgs/String` 诊断输出，不替代 `ControlHealth` 或控制参考契约。

## 7. ACTIVE / REFERENCE / INFRASTRUCTURE

**ACTIVE_PRODUCTION**：TowerProfile、FrontGeometry、HubRefine、BladeRestAngle、BladeBBox 的 C++ owner；C++ BladePathPlanner / BladeExecutor；MissionFsm、ControlManager、三个 controller、CommandLimiter、ControllerNode、SafetyMonitor；Mapping、定位适配、Livox 裁剪以及 bringup。对应可执行文件见第 2、6、8 节。

**REFERENCE_ONLY**：以下全部保留，用于参考、oracle 或维护中的测试，**不是生产 authority**，生产 launch/config 不启动这些实现：

- `scripts/停机角估计.py`
- `scripts/tower_profile_velocity_climb.py`
- `scripts/automatic_tower_profile_filter.py`
- `scripts/front_geometry_climb_stop.py`
- `scripts/fermat_hub_optimizer.py`
- `scripts/blade_rest_angle_estimator.py`
- `scripts/blade_bbox_inspection_planner.py`
- `scripts/blade_control_flight_point_generator.py`
- `scripts/blade_bbox_inspection_flight_controller.py`
- `scripts/blade_flight_point_px4_controller.py`
- `src/wtb_perception/python/wtb_perception/blade_bbox_tracker.py`
- `src/wtb_perception/python/wtb_perception/blade_geometry.py`
- `src/wtb_perception/python/wtb_perception/blade_bbox_conversion.py`

**REQUIRED_SIM_INFRASTRUCTURE**：`scripts/仿真环境启动/multirotor_communication.py`（命令桥、自动起飞交接）与 `scripts/仿真环境启动/get_local_pose.py`（Gazebo truth → vision odometry）。它们由自动化 profile 启动，不属于应删除的旧 Python 业务算法。

## 8. 生产入口

| 入口 | 当前组成 / 用途 |
|---|---|
| `roslaunch wtb_bringup inspection_sim.launch` | 组合 `px4/Wind_Turbine_2.launch` 与 `inspection_runtime.launch`；支持 workspace_path、world、gui、paused、use_rviz |
| `roslaunch wtb_bringup inspection_real.launch` | 组合 shared runtime；硬件 MAVROS、定位与 Livox 必须由现有部署入口预先提供；不是实机全栈启动或实机验收声明 |
| `src/wtb_bringup/launch/inspection_runtime.launch` | Livox 裁剪、Mapping、`wtb_control/controller.launch`、tower_profile_node、front_geometry_node、HubRefine、blade_bbox_node、blade_path_planner_node、blade_executor_node |
| `src/wtb_control/launch/controller.launch` | 加载 `src/wtb_control/config/controller.yaml`，启动 inspection_mission_fsm_node、controller_node、safety_node |
| `src/wtb_perception/launch/rotor_geometry_pipeline.launch` | 可组合 front_geometry_node、hub_refine_node、blade_rest_angle_node；shared runtime 传入 false / true / false |
| `config/auto_simulation.yaml` | `scripts/automation/run_simulation_batch.py` 的自动化 profile：full_pipeline，当前默认多角度、repeats=2 |
| `config/auto_simulation_wind_turbine_2_inspection.yaml` | 同一 runner 的 inspection_only profile，当前默认多角度、repeats=1 |

Launch 文件负责进程组合；YAML profile 负责实验角度、重复、进程分阶段启动、readiness、记录和完成/降落流程。45°、一次是已接受验收范围，不是两份 profile 的全部默认取值。

**当前入口差异**：两份 profile 直接组合 `px4/Wind_Turbine_2.launch`、子系统 launch 和 C++ 节点，并显式启动 `blade_rest_angle_node`、两个仿真基础脚本，裁剪参数为 `max_range:=30.0`。它们当前没有调用 `wtb_bringup/inspection_sim.launch`。shared runtime 关闭 rest-angle，也没有启动两个基础脚本；sim include 本身不补齐它们。因此不能将单独的 bringup launch 等同于完整自动化验收链。使用 shared runtime 时需外部提供这些必要组件，不能再重复启动整份 profile 造成多实例。本冻结票不修正这些组成差异。

## 9. Safety V1

`SafetyNode` 汇集输入，纯评估核心 `SafetyMonitor` 被动产生 `SafetyStatus`：`OK`、`DEGRADED`、`HOLD_REQUIRED`、`ABORT_REQUIRED`。当前五类原因与级别为：

| 原因 | 当前级别 |
|---|---|
| `ODOM_TIMEOUT` | HOLD_REQUIRED |
| `CLOUD_TIMEOUT` | DEGRADED |
| `TARGET_INVALID` | HOLD_REQUIRED |
| `CONTROLLER_STALE` | ABORT_REQUIRED |
| `MODE_MISMATCH` | HOLD_REQUIRED |

多个原因按位合并，level 取最高级别。`safetyRequirementsFor` 按任务阶段选择输入：Tower 用 current_cloud_world；Hub WAIT_GEOMETRY / HOLD_AND_REFINE 用 occupied_cloud，ALIGN_TARGET / HOLD_AND_REFINE 检查 Hub control reference；Blade WAIT_READY / BUILD_BBOX / EXECUTE_PATH 用 cloud_without_tower，EXECUTE_PATH / RETURN 检查 ActivePointPair。WAIT_READY 需要 odom；飞行活动阶段需要 odom、controller health 与配置要求的 MAVROS/OFFBOARD。Health 新鲜度和 mode 状态分别判断，ready 字段不能代替所有安全判定。

**SafetyMonitor 不直接发布飞行命令。当前 Mission 与 Control 不订阅 SafetyStatus，不执行基于该消息的自动干预。** HOLD_REQUIRED / ABORT_REQUIRED 是评估等级，不代表系统已经 HOLD / ABORT。现有 ControllerNode watchdog、控制有效性保护及 Mission 自有故障判断仍各自存在。

## 10. V1 非目标

本冻结不开展更深的 VehicleInterface 提取、统一 watchdog authority、dashboard / 可视化润色、包美化或广泛搬迁，也不移除有参考/oracle/测试价值的 REFERENCE_ONLY 实现。

## 11. 架构不变量

- 一个正式巡检飞行命令发布者：`wtb_control/controller_node`；桥只负责下游飞控接入和既有起飞交接。
- 每个业务状态只有一个 owner；Mission 子任务状态、Hub 内部精化状态、Blade 局部执行状态不可混为同一 authority。
- Core 算法不发布 ROS 消息；ROS 节点/adapter 负责传输。Managers 协调状态和组件，低层算法保留在各自算法类。
- Perception 不控制车辆；Planning 不控制车辆；三个 controller 产出参考，共享 CommandLimiter 后才发布。
- Marker / MarkerArray 仅用于可视化；正式 Blade 控制输入是 typed ActivePointPair。
- 旧文件或注释中的 ACTIVE Python Blade 算法不构成生产 authority；REFERENCE_ONLY 不得由生产 launch/config 启动。
- Mission authority / epoch、target identity、阶段完成身份及时间约束必须保留；ACTIVE 不等于 EXECUTED，已完成前缀不可改写。
