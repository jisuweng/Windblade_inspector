# ROS 运行时契约

本文记录 `config/auto_simulation.yaml` 当前启动链的实际行为，作为后续重构前的基线。结论来自源码、启动配置和现有 bag 的静态核对；它不是目标架构设计，也不授权改变现有接口。

## 基线入口与边界

- 任务编排：`config/auto_simulation.yaml`。
- 仿真入口：`wind_farm_realistic_pitched_90.launch`。
- 点云裁剪：`livox_to_pointcloud2.launch`，当前批处理显式传入 `max_range:=30.0`。
- Mapping：`wtb_pointcloud_mapping/launch/wtb_inspection.launch` 与 `config/mapping.yaml`。
- 业务节点：下文九个 Python 节点。
- 默认业务坐标系：`map`；`/wtb/odom` 是以首次 vision odometry 平移原点后的局部任务坐标。

### 已确认的刻意设计：双点云架构

`/livox/lidar` 与 `/livox/lidar_filtered` 同时存在是 **Intentional dual point-cloud architecture**，不是 Bug。

- `/livox/lidar`：原始 Livox 数据，可供 Mapping、原始记录和需要完整环境信息的消费者使用。
- `/livox/lidar_filtered`：经过 FOV、距离或空间范围裁剪的数据，供需要降低干扰和计算量的消费者使用。
- 当前 `mapping.yaml` 明确让 Mapping 使用原始 `/livox/lidar`；这是允许且有意的配置。
- Mapping 输出的 `/wtb/current_cloud_world` 进入塔筒剔除；占据栅格只接收 `/wtb/cloud_without_tower`，不会直接把原始世界点云写入栅格。
- 后续重构不得以“统一入口”为由删除、合并或强制替换这两个 Topic。

## 前置节点简表

| 节点 | 输入 | 输出 | 关键语义 |
|---|---|---|---|
| `livox_to_pointcloud2` | `/livox/lidar` `livox_laser_simulation/CustomMsg`，队列 10 | `/livox/lidar_filtered` 同类型，队列 10 | 保留消息时间；按 FOV/距离裁剪；默认保留输入 frame，除非配置 `output_frame_id` |
| `initial_pose_frame` | `/iris_0/mavros/vision_odom/odom` `nav_msgs/Odometry`，队列 20 | `/wtb/odom`，队列 20；同时发 TF | 首帧位置作为平移原点；时间戳沿用输入；这是任务局部坐标，不等于任意真实定位源 |
| `wtb_mapping_node` | `/livox/lidar`、`/wtb/odom`、`/wtb/cloud_without_tower` | `/wtb/current_cloud_world`、`/wtb/occupied_cloud`、`/wtb/free_cloud`、`/wtb/uav_path`、`/wtb/map_debug_info` | 原始点云形成当前世界点云；塔筒剔除点云单独更新占据栅格；世界 frame 为 `map` |

## 1. automatic_tower_profile_filter

### Node / Source

- Node：`automatic_tower_profile_filter`
- Source：`scripts/automatic_tower_profile_filter.py`

### Subscribers

| Topic | Type / queue | Callback | Frame expectation | Timestamp semantics |
|---|---|---|---|---|
| `/wtb/current_cloud_world` | `sensor_msgs/PointCloud2` / 1 | `cloud_cb` | 非空；须与 odom、模型 frame 一致，默认 `map` | 必须有效且单调；作为本次滤波及输出 stamp |
| `/wtb/odom` | `nav_msgs/Odometry` / 5 | `odom_cb` | 非空；与模型一致 | 保存最新 odom；用 odom stamp 发布随高度变化的 reference |
| `/wtb/climb/stop_at_position` | `std_msgs/Bool` / 1 | `stop_position_cb` | 无 frame | latched 业务事件，本消息无时间戳 |
| `/wtb/front_geometry_stop/hub` | `geometry_msgs/PointStamped` / 1 | `hub_position_cb` | 与模型一致 | hub stamp 表示估计观测时间 |

### Publishers

| Topic | Type / queue / latch | Frame | Timestamp semantics |
|---|---|---|---|
| `/wtb/cloud_without_tower` | `PointCloud2` / 1 / no | 继承输入 | 继承本次输入 cloud stamp |
| `/wtb/removed_tower_cloud` | `PointCloud2` / 1 / no，可关闭 | 继承输入 | 继承输入 stamp |
| `/wtb/tower_profile/markers` | `MarkerArray` / 1 / no，可关闭 | 模型 frame | 当前处理时间/模型数据时间 |
| `/wtb/tower_profile/status` | `String` / 1 / yes | 无 | JSON 文本，无独立 Header |
| `/wtb/tower_profile/ready` | `Bool` / 1 / yes | 无 | 表示已有可用模型，不等于 `TOWER_FROZEN` |
| `/wtb/tower_profile/reference` | `PointStamped` / 1 / no | odom/model frame | 随 odom 或 cloud 更新；`x/y` 为塔心，`z` 字段承载当前高度半径 |
| `/wtb/tower_profile/axis_reference` | `PointStamped` / 1 / yes | 模型 frame | 当前塔轴参考的精确 stamp |
| `/wtb/tower_profile/axis_reference_identity` | `Header` / 1 / yes | 与 axis reference 相同 | `seq` 是随机非零起始的模型 generation；stamp/frame 必须与 reference 对应；零 Header 表示失效 |

### Services / Parameters / Timer / Thread

- Services：无。
- Parameters：全部由 `argparse` CLI 提供；当前自动任务未覆盖时使用源码默认值。分组包括 Topic、bootstrap、拟合稳定性、半径/高度分箱、tracking、遮挡冻结、剔除边界和可视化。没有私有 ROS param 加载。
- Timer：无。点云回调驱动重计算；`--publish-rate <= 0` 时处理每帧，否则在回调内限频。
- Thread：rospy 回调线程共享 `threading.Lock`；无后台 worker。

### Internal State

主状态为 `WAITING_ODOM → COLLECTING_BOOTSTRAP → FITTING → VERIFYING_MODEL → LEARNING_TOWER → TOWER_FROZEN`。另有 bootstrap 点缓存、当前/候选模型、稳定计数、拟合与发布时刻、最后输入 stamp、冻结/停机位置、hub 高度、axis generation、遮挡连续帧与统计量。检测到 ROS 时间回退时会重置会话状态。

## 2. front_geometry_climb_stop

### Node / Source

- Node：`front_geometry_climb_stop`
- Source：`scripts/front_geometry_climb_stop.py`

### Subscribers

| Topic | Type / queue | Callback | Frame expectation | Timestamp semantics |
|---|---|---|---|---|
| `/wtb/cloud_without_tower` | `PointCloud2` / 1，buffer `2^24` | `_cloud_callback` | 严格 `map` | 保存有界时间窗；处理最新且未处理的 cloud stamp；默认 1 s 后视为陈旧 |
| `/wtb/odom` | `Odometry` / 50 | `_odom_callback` | `map` | 按 cloud stamp 插值，默认最大同步误差由实现约束 |
| `/wtb/climb/fsm_state` | `String` / 1 | `_fsm_callback` | 无 | 只在 `TOWER_CLIMB` 执行检测；消息本身无时间戳 |

### Publishers

| Topic | Type / queue / latch | Frame | Timestamp semantics |
|---|---|---|---|
| `/wtb/climb/stop` | `Bool` / 1 / yes | 无 | 启动先发 false；确认后 true 并保持；无事件时间 |
| `/wtb/climb/stop_at_position` | `Bool` / 1 / yes | 无 | 与 stop 同次确认 |
| `/wtb/front_geometry_stop/candidate` | `Bool` / 1 / no | 无 | 每个已处理观测一条 |
| `/wtb/front_geometry_stop/confirmed` | `Bool` / 1 / yes | 无 | 启动 false，触发 true |
| `/wtb/front_geometry_stop/hub` | `PointStamped` / 1 / no | `map` | 候选观测的 cloud stamp |
| `/wtb/front_geometry_stop/normal` | `Vector3Stamped` / 1 / no | `map` | 候选观测的 cloud stamp |
| `/rotor_normal` | `Vector3Stamped` / 1 / yes | `map` | 确认观测 stamp |
| `/rotor_plane_point` | `PointStamped` / 1 / yes | `map` | 确认观测 stamp |
| `/wtb/blade_inspection/coarse_geometry_ready` | `Bool` / 1 / yes | 无 | coarse normal/plane 已锁存；无 Header |
| `/wtb/front_geometry_stop` | `String` / 1 / yes | 无 | JSON 状态，内部含 `stamp_s` 时才可关联观测 |
| `/wtb/front_geometry_stop/markers` | `MarkerArray` / 1 / yes | `map` | 来自观测时间 |

### Services / Parameters / Timer / Thread

- Services：无。
- Parameters：仅三个公开 CLI 参数（stop Topic、stop-position Topic、`stop_lead_m`）；其余 Topic、`rate=10 Hz`、窗口、seed、`confirmation_hold_s=10`、`input_timeout_s=1` 和算法阈值为硬编码/数据类默认值。
- Timer：10 Hz，选择同步 cloud/odom、执行 FrontGeometry、投票、发布状态和一次性停止事件。
- Thread：回调写入 cloud/odom deque；`RLock` 保护缓存，另有非阻塞 process lock 防止 Timer 重入。
- 内部状态：cloud/odom 窗口、最新处理 stamp、FSM 镜像、trigger latch；确认门使用默认 5 帧窗口中 4 票、hub MAD 限制、代表 hub、10 s 保持和 `hub_z - 1 m` 高度门。

## 3. 停机角估计

### Node / Source

- Node：`blade_inspection_pipeline_not_import`
- Source：`scripts/停机角估计.py`
- 结构：单一 ROS 进程通过 `compile/exec` 加载两个内嵌源码字符串，实例化 `FermatHubOptimizer` 与 `BladeRestAngleEstimator`。

### FermatHubOptimizer subscribers

| Topic | Type / queue | Callback | Frame / time contract |
|---|---|---|---|
| `/wtb/occupied_cloud` | `PointCloud2` / 1，16 MiB buffer | `_occupancy_cb` | 默认 `map`；revision 自增；搜索只接受 target 到位之后、stamp 也更新的地图 |
| `/blade_cluster_cloud` | `PointCloud2` / 1，可选 | `_blade_cloud_cb` | 仅 `use_blade_cloud_hints=true` 时订阅 |
| `/rotor_normal` | `Vector3Stamped` / 1 | `_paper_normal_cb` | `map`，确认观测 stamp |
| `/rotor_plane_point` | `PointStamped` / 1 | `_paper_plane_cb` | `map`，确认观测 stamp |
| `/wtb/odom` | `Odometry` / 1 | `_paper_odom_cb` | 默认 `map`；接收时间默认 1 s 超时 |
| `/wtb/climb/stop` | `Bool` / 1 | `_paper_stop_cb` | latched 入口事件，无 identity |
| `/wtb/blade_inspection/coarse_geometry_ready` | `Bool` / 1 | `_coarse_ready_cb` | 与 coarse normal/plane 共同作为门控 |
| `/wtb/blade_inspection/target_reached_id` | `Header` / 1 | `_target_reached_cb` | 必须精确回显 active target 的 `seq + stamp + frame_id` |

### FermatHubOptimizer publishers

| Topic | Type / queue / latch | Frame / timestamp contract |
|---|---|---|
| `/fermat_hub`、`/hub_center` | `PointStamped` / 1 / yes | `map`；同一 geometry identity stamp |
| `/blade_direction`、`/bri_points` | `PoseArray` / 1 / yes | `map`；与 hub 同 stamp |
| `/fermat_hub_visualization` | `MarkerArray` / 1 / yes | `map`；调试可视化 |
| `/wtb/blade_inspection/target_pose` | `PoseStamped` / 1 / no | target 创建时生成严格递增 stamp；5 Hz heartbeat 重发同一业务目标，不改变 identity |
| `/wtb/blade_inspection/target_identity` | `Header` / 1 / yes | `seq` 为目标编号，stamp/frame 与 target 完全相同；零 Header 使目标失效 |
| `/wtb/blade_inspection/target_ready` | `Bool` / 1 / yes | active target 是否可用 |
| `/wtb/blade_inspection/phase` | `String` / 1 / yes | Fermat 子状态，无时间戳 |
| `/wtb/blade_inspection/geometry_converged` | `Bool` / 1 / yes | 几何收敛门；最终 target 尚需 ACK |
| `/wtb/blade_inspection/geometry_converged_identity` | `Header` / 1 / yes | 收敛几何的 stamp/frame identity；零 Header 失效 |
| `/wtb/blade_inspection/alignment_complete` | `Bool` / 1 / yes | 最终收敛 target 收到精确 ACK 后为 true |
| `/wtb/blade_inspection/oriented_rotor_normal` | `Vector3Stamped` / 1 / yes | 与发布几何同一 stamp/frame |

### BladeRestAngleEstimator interfaces

- Subscribers（均 queue 1）：`/hub_center` `PointStamped`、`/blade_direction` `PoseArray`、`/wtb/blade_inspection/oriented_rotor_normal` `Vector3Stamped`、`/wtb/tower_profile/axis_reference` `PointStamped`、`/wtb/tower_profile/axis_reference_identity` `Header`、可选 `/wtb/tower_profile/ready` `Bool`、`geometry_converged` `Bool`、`geometry_converged_identity` `Header`。
- Publishers（均 queue 1、latched）：`/blade_id` `String`、`/rest_angle` `Float32MultiArray`、`/wtb/blade_inspection/rotor_rest_angle` `Float32`、`/blade_rest_angle_markers` `MarkerArray`。
- 输出数组/String/Float32 无 Header；几何配对依赖输入 Header identity 后再计算，marker 用当前发布时间。

### Services / Parameters / Timer / Thread / State

- Services：无。
- Parameters：`~fermat/*`、全局 `/occupancy_grid/resolution`、兼容 `~target_distance`，以及 `~rest_angle/*`。当前自动启动未显式覆盖时使用源码默认；算法阈值多且集中在 `_load_paper_params`。
- Timers：Fermat coordinator 默认 5 Hz；target heartbeat 默认 5 Hz；停机角计算 5 Hz。
- Thread：两个组件各用 `RLock`；rospy 回调和三个 Timer 共享进程。
- Fermat 状态：`WAIT_CLIMB_STOP → WAIT_COARSE_GEOMETRY → WAIT_NEW_OCCUPANCY_MAP ↔ SEARCHING_BRI → WAIT_TARGET_REACHED ... → WAIT_FINAL_TARGET_REACHED → GEOMETRY_CONVERGED`，失败进入 `FAILED_HOLD`。关键缓存包括 target identity、map revision、到位时刻、搜索原点、迭代/失败计数、锁定 normal/radius、上轮几何。
- 超时默认：target 到位 180 s、整个 session 600 s、odom 1 s；最大 8 次外层迭代、连续搜索失败 30 次。

## 4. tower_profile_velocity_climb

### Node / Source

- Node：`tower_profile_velocity_climb`
- Source：`scripts/tower_profile_velocity_climb.py`
- 角色：当前 Mission State 的唯一所有者；塔筒阶段的速度命令所有者。

### Subscribers

| Topic | Type / queue | Callback / meaning |
|---|---|---|
| `/wtb/odom` | `Odometry` / 1 | `odom_cb`，姿态与新鲜度 |
| `/wtb/tower_profile/reference` | `PointStamped` / 1 | `reference_cb`，塔心/半径 fallback |
| `/wtb/current_cloud_world` | `PointCloud2` / 1 | `cloud_cb`，前方表面距离 |
| `/wtb/climb/stop` | `Bool` / 1 | `stop_cb`，latched 任务事件 |
| `/wtb/blade_inspection/target_pose` | `PoseStamped` / 1 | target 候选 |
| `/wtb/blade_inspection/target_identity` | `Header` / 1 | 与 pose 配对的不可变业务 ID |
| `/wtb/blade_inspection/target_ready` | `Bool` / 1 | target 有效门 |
| `/wtb/blade_inspection/stage_complete` | `Header` / 10 | 叶片阶段完成事件 |
| `/wtb/blade_inspection/fault` | `String` / 10 | 叶片执行/PX4 故障 |
| `alignment_complete`、`geometry_converged`、`px4_ready` | `Bool` / 1 | 几何/控制准备门 |
| `/rest_angle` | `Float32MultiArray` / 1 | 三叶片停机角 |
| `/blade_id` | `String` / 1 | 停机角状态/标签 |
| `/hub_center` | `PointStamped` / 1 | hub 几何准备 |
| `oriented_rotor_normal` | `Vector3Stamped` / 1 | 法向准备 |
| `/blade_direction`、`/bri_points` | `PoseArray` / 1 | 叶片方向与 BRI 准备 |
| `/wtb/cloud_without_tower` | `PointCloud2` / 1 | 叶片阶段输入新鲜度 |

所有带 Header 的任务几何默认要求与 odom 同 frame；新鲜度默认 1 s。无 Header 的 Bool/String 只能依赖 latch、接收顺序和本地状态解释。

### Publishers

| Topic | Type / queue / latch | Semantics |
|---|---|---|
| `/xtdrone/iris_0/cmd_vel_enu` | `Twist` / 1 / no | 塔筒爬升、hub 对齐/保持命令；无 Header；进入叶片阶段前先发约 0.5 s 零速并永久 unregister |
| `/wtb/climb/fsm_state` | `String` / 1 / yes | Mission State 权威值；无 epoch/stamp |
| `/wtb/blade_inspection/current_blade_id` | `Int32` / 1 / yes | 当前叶片 1..N |
| `/wtb/blade_inspection/target_reached_id` | `Header` / 1 / no | 精确回显 target identity；保持阶段每 0.5 s 幂等重发 |

### Services / Parameters / Loop / Thread / State

- Services：无。
- Parameters：全部 CLI；Topic、30 Hz、距离/PID/限速/yaw、target 确认与到位、freshness、blade 数量等。当前 runner 使用默认值。
- Loop：主线程 `rospy.Rate(30)`；无 ROS Timer。回调线程与主循环通过 `RLock` 共享状态。
- 内部状态：权威 FSM、进入时刻、blade ID、stop latch、tower publisher 是否释放、odom/cloud/reference、target candidate/accepted/identity/ACK、确认计数、stage/fault pending、所有几何 ready 标志、PID 和记忆量。
- `stage_complete` 校验：`seq == current_blade_id`、`frame_id == current FSM`、stamp 不早于状态进入，且年龄在 `[-0.1, 2.0] s`。

## 5. blade_bbox_inspection_planner

### Node / Source

- Node：`blade_bbox_inspection_planner`
- Source：`scripts/blade_bbox_inspection_planner.py`

### Subscribers

均为 private ROS param 可覆盖。除 active point queue 10、cloud queue 1 且 buffer `2^26` 外，其余 queue 1。

| Default topic | Type | Role / time-frame contract |
|---|---|---|
| `/hub_center` | `PointStamped` | hub 基准；默认 `map` |
| `oriented_rotor_normal` | `Vector3Stamped` | 有向法向 |
| `/blade_direction` | `PoseArray` | 三叶片方向 |
| `/blade_id` | `String` | 停机角结果/标签 |
| `/wtb/blade_inspection/current_blade_id` | `Int32` | 当前 Mission 叶片；参数名仍为 `front_blade_id_topic` |
| `/rest_angle` | `Float32MultiArray` | 停机角数组 |
| `/wtb/odom` | `Odometry` | UAV 位置；不直接订阅 Gazebo world pose |
| `/hub_circle_radius` | `Float32` | 可选根部尺度 |
| `/wtb/climb/fsm_state` | `String` | 实际任务启停门 |
| `/bri_points` | `PoseArray` | BRI 几何 |
| `/wtb/tower_profile/axis_reference` | `PointStamped` | 塔轴参考 |
| `/blade_inspection/requested_path` | `String` | 当前请求段 |
| `/blade_inspection/active_point` | `wtb_interfaces/InspectionPoint` | 黄色方向修正采样 |
| `/wtb/cloud_without_tower` | `PointCloud2` | 叶片点提取；严格 frame match；记录 cloud/extension stamp |

### Publishers / Service

| Topic | Type / queue / latch | Semantics |
|---|---|---|
| `/blade_bbox` | `Marker` / 1 / no | RViz 包围盒，不是结构化控制接口 |
| `/blade_points` | `PointCloud2` / 1 / no | 累计叶片点，默认 `map`，使用输入/当前计算 stamp |
| `/inspection_paths` | `MarkerArray` / 1 / no | 规划预览可视化，不是执行器路径输入 |
| `/blade_bbox_status` | `Marker` / 1 / no | 调试状态 |
| `/blade_bbox/selected_blade_id` | `Int32` / 1 / yes | 选择结果 |
| `/blade_bbox/state` | `wtb_interfaces/BladeBBox` / 1 / yes | 结构化 bbox；含 `valid/stable/frozen`、`last_cloud_stamp`、`last_extension_stamp` |
| `/blade_bbox/freeze` | `std_srvs/SetBool` | **实际注册**；冻结/解冻结构化观察盒 |

### Parameters / Timer / Thread / State

- Parameters：约百个 `~private` ROS params，分为 Topic/服务、根部 ROI、连续增长、UAV 门控、稳定判定、平滑与边界、累计点云、中心线/路径、黄色方向修正、显示日志、严格 frame、可选静态几何。
- Timer：无；输入回调驱动初始化、扩展和发布。
- Thread：`RLock` 保护所有共享几何和 mission 镜像。
- 内部状态：planner enabled、几何是否初始化/稳定/冻结、当前叶片、三轴与六边界、输入 identities/stamps、累计点云、初始窗口、无新点计数、稳定计时、锁定横截面、黄色实际观察点和渐进方向修正。
- `planner_enable_topic` 参数与 `_planner_enable_callback` 存在，但当前构造函数未注册该 Subscriber；实际门控来自 Mission FSM。此事实列入 findings，不在本阶段判断意图或修改。

## 6. blade_control_flight_point_generator

### Node / Source

- Node：`blade_control_flight_point_generator`
- Source：`scripts/blade_control_flight_point_generator.py`
- 当前默认 `~generation_mode=snake`，实例化 `BladeSnakePathGenerator`；同文件还保留 legacy `BladeControlFlightPointGenerator`。

### Snake mode interfaces

| Direction | Topic | Type / queue / latch | Contract |
|---|---|---|---|
| Sub | `/blade_bbox/state` | `BladeBBox` / 1 | 主几何，blade 切换后要求新点云 stamp 不早于 bbox |
| Sub | `/blade_points` | `PointCloud2` / 1，buffer `2^25` | 表面采样；frame 与 bbox 一致 |
| Sub | `/blade_inspection/requested_path` | `String` / 1 | executor 请求段 |
| Sub | `/blade_inspection/active_point` | `InspectionPoint` / 1 | 滚动 lookahead/已执行前缀 |
| Sub | `/blade_inspection/transition_start` | `PointStamped` / 1 | 转场起点 |
| Sub | `/wtb/climb/fsm_state` | `String` / 1 | FSM 到 path ID 的镜像映射 |
| Sub | `/wtb/blade_inspection/current_blade_id` | `Int32` / 1 | 当前叶片 |
| Pub | `/blade_inspection/paths` | `InspectionPathArray` / 1 / yes | 结构化路径；含 path version、bbox stable、每点飞行/观察点 |
| Pub | `/blade_inspection/path_markers` | `MarkerArray` / 1 / yes | RViz |
| Pub | `/blade2_approach_point` | `PointStamped` / 1 / yes | 兼容接近点输出 |

路径 Header 默认 `map`，stamp 基于当前有效几何/发布时间；`path_version` 只在内容签名变化时增加。路径名称固定为 `approach_blade → yellow → transition_yellow_to_red → red → transition_red_to_purple → purple → transition_purple_to_blue → blue → return_to_hub_front`。

### Parameters / Timer / Thread / State

- Services：无。
- Parameters：private ROS params；mode、Topic、采样间距/安全距离、滚动 lookahead/buffer/速度、截面点选择与 percentile、门限/平滑、叶尖一次探测和发布频率。默认发布 10 Hz。
- Timer：snake 10 Hz（可配），按请求路径重新生成/发布；legacy 类也有自己的 Timer，但 snake 模式不实例化它。
- Thread：`RLock`；回调与 Timer 共享 bbox、点云、活动索引和缓存。
- 内部状态：bbox/blade/stamps、锁定飞行横截面、请求段、FSM 镜像、活动点索引、已请求/归档路径、转场路径缓存、叶尖探测、path version/signature。

## 7. blade_bbox_inspection_flight_controller

### Node / Source

- Node：`blade_bbox_inspection_flight_controller`
- Source：`scripts/blade_bbox_inspection_flight_controller.py`
- 角色：叶片路径阶段执行器；不直接发布 PX4/XTDrone 命令。

### Subscribers

| Topic | Type / queue | Contract |
|---|---|---|
| `/blade_inspection/paths` | `InspectionPathArray` / 1 | 路径版本、稳定性和各段点列 |
| `/blade_bbox/state` | `BladeBBox` / 1 | live/frozen 新鲜度与 blade 配对 |
| `/blade2_arrived` | `Bool` / 1 | legacy/兼容到达输入 |
| `/blade2_approach_point` | `PointStamped` / 1 | 接近点兼容输入 |
| `/wtb/odom` | `Odometry` / 1 | 真正的路径到点判定；默认 3 s timeout |
| `/wtb/climb/fsm_state` | `String` / 1 | 权威 FSM 镜像 |
| `/wtb/blade_inspection/current_blade_id` | `Int32` / 1 | 当前 blade |
| `/single_blade_inspection/selected_blade_id` | `Int32` / 1 | 仅 single blade mode 订阅 |

### Publishers

除事件外均 queue 1、latched：`/blade_inspection/requested_path` `String`、`/front_blade_id` `Int32`、`/blade_inspection/transition_start` `PointStamped`、`/blade_inspection/active_point` `InspectionPoint`、三个 `active_{flight,control,observation}_point` `PointStamped`、`/blade_inspection/desired_yaw` `Float64`、`/blade_inspection/active_speed` `Float32`、`/blade_inspection/state` `String`、`/blade_inspection/progress` `Float32MultiArray`、`/blade_inspection/active_point_pair` `MarkerArray`、`/blade_inspection/mission_markers` `MarkerArray`。

- `/wtb/blade_inspection/stage_complete`：`Header`，queue 10，非 latch；`seq=blade_id`、`frame_id=当前 Mission FSM state`、`stamp=完成时刻`。
- `/wtb/blade_inspection/fault`：`String`，queue 10，非 latch；无 Header。
- `active_point_pair` 用 Marker namespace 表示 control/flight 对，Header 提供 `map` 与当前 stamp；它既是可视化载体，也是 PX4 controller 的实际输入协议。

### Services / Parameters / Timer / Thread / State

- Service clients：`/blade_bbox/freeze` `SetBool`、`/fly_to_hub_front/release` `Trigger`。后者是否存在由外部系统决定，调用有短超时/异常处理。
- `start/pause/resume/stop` 名称和本地 handler 保留，但 **未注册 ROS services**；当前只有主 FSM 可驱动任务。
- Parameters：约 60 个 private ROS params，包含 Topic/服务、blade 顺序、速度、到点/yaw/hold、path/bbox/cloud freshness、滚动路径重连、稳定时间、可视化。
- Timer：默认 20 Hz，发布当前活动点对、推进路径点、检查输入、完成阶段。
- Thread：`RLock`；回调/Timer 共享状态。
- 内部状态：Mission FSM 镜像、执行器局部状态（含 `WAIT_FOR_PATH`、`WAIT_YELLOW_EXTENSION`、`PAUSED`、`ERROR`）、blade/段/索引、进入时刻、hold 计时、bbox/path 版本与 freshness、重连桥接、已发 completion key。
- live cloud 阶段为 approach/yellow；yellow 后要求 bbox frozen，允许 cloud stamp 变旧。

## 8. blade_flight_point_px4_controller

### Node / Source

- Node：`blade_flight_point_px4_controller`
- Source：`scripts/blade_flight_point_px4_controller.py`
- 角色：把 executor 的活动点对转换为 XTDrone ENU Pose；不是 Mission FSM owner。

### Subscribers / Publishers

| Direction | Topic | Type / queue / latch | Contract |
|---|---|---|---|
| Sub | `/blade_inspection/active_point_pair` | `MarkerArray` / 1 | 默认 1 s timeout；提取 control/flight 成对点，要求有效 frame/stamp |
| Sub | `/iris_0/mavros/local_position/pose` | `PoseStamped` / 1 | MAVROS local，默认 1 s timeout |
| Sub | `/iris_0/mavros/local_position/velocity_local` | `TwistStamped` / 1 | 实际速度滤波 |
| Sub | `/iris_0/mavros/state` | `mavros_msgs/State` / 1 | armed/OFFBOARD 门 |
| Sub | `/blade_inspection/active_speed` | `Float32` / 1 | 任务速度 |
| Sub | `/wtb/odom` | `Odometry` / 20 | 与 local pose 配对估计 map→local 平移 |
| Sub | `/wtb/climb/fsm_state` | `String` / 1 | 只在九个 blade active state 启用；切状态清目标 |
| Pub | `/xtdrone/iris_0/cmd_pose_enu` | `Pose` / 1 / no | **延迟创建**；仅 active FSM 且塔筒速度 publisher 已释放后存在；消息无 Header |
| Pub | `/blade_px4_controller/target_local` | `PoseStamped` / 1 / yes | 调试目标，local frame/current stamp |
| Pub | `/blade_px4_controller/status` | `String` / 1 / yes | 局部 phase 与错误文本 |
| Pub | `/wtb/blade_inspection/fault` | `String` / 10 / no | 故障上报主 FSM |
| Pub | `/wtb/blade_inspection/px4_ready` | `Bool` / 1 / yes | controller 输入/状态准备门 |

### Services / Parameters / Timer / Thread / State

- Service clients：`/iris_0/mavros/set_mode` `mavros_msgs/SetMode`、`/iris_0/mavros/cmd/arming` `mavros_msgs/CommandBool`；不注册 service。
- Parameters：46 个左右的 private ROS params，含 namespaces/Topic、固定 backend=`xtdrone_pose`、target mode=`latest`、坐标模式、20 Hz、prestream 2 s、速度/yaw/到点、offset 采样和异常阈值、新鲜度、OFFBOARD/arm 策略、冲突检测。
- Timer：默认 20 Hz；检查 FSM/输入、prestream、模式/解锁、坐标转换、移动位置 setpoint 和状态。
- Thread：`RLock`；回调与 Timer 共享点对、两套 pose 历史、offset 和 controller phase。
- 局部 phase：`DISABLED → PRESTREAM → WAITING_OFFBOARD → WAITING_ARM → ACTIVE ↔ ARRIVED`，故障锁存为 `ERROR`。
- map→local：选择时间差不超过 0.1 s 的 pose 对，至少 20 样本取中值；残差超过 0.30 m、5 次且持续 0.5 s 后 fault。
- 该节点有输入 freshness 和故障 HOLD，但它发布给桥的 `Pose` 无 timestamp/TTL；底层桥仍可无限保留最后一次 Pose。

## 9. multirotor_communication

### Node / Source

- Node：当前参数 `iris 0` 下为 `iris_0_communication`
- Source：`scripts/仿真环境启动/multirotor_communication.py`
- 角色：XTDrone Topic 到 MAVROS raw setpoint 的最终桥；本进程是 `/iris_0/mavros/setpoint_raw/local` 的唯一预期 publisher。

### Subscribers

| Topic | Type / queue | Callback / contract |
|---|---|---|
| `/iris_0/mavros/state` | `State` / 1 | 连接、armed、mode |
| `/iris_0/mavros/local_position/pose` | `PoseStamped` / 1 | 当前 pose/yaw，供 HOLD/自动起飞 |
| `/iris_0/mavros/altitude` | `Altitude` / 1 | 高度状态 |
| `/xtdrone/iris_0/cmd` | `String` / 3 | mode/arm/land 等 legacy 命令 |
| `/xtdrone/iris_0/auto_takeoff_offboard` | `Float32` / 1 | 一键起飞高度 |
| `/xtdrone/iris_0/cmd_pose_flu`、`cmd_pose_enu` | `Pose` / 1 | 位置+yaw；无 Header、无 source ID |
| `/xtdrone/iris_0/cmd_vel_flu`、`cmd_vel_enu` | `Twist` / 1 | 速度+yaw rate；零输入可触发本地 hover |
| `/xtdrone/iris_0/cmd_accel_flu`、`cmd_accel_enu` | `Twist` / 1 | 加速度+yaw rate；当前调用参数疑似不匹配，见 findings |

### Publishers / Services

- `/iris_0/mavros/setpoint_raw/local`：`mavros_msgs/PositionTarget`，queue 1，非 latch；主循环固定 30 Hz 重发内存中的 `target_motion`。`header.stamp` 未被显式刷新，真正模式由 `coordinate_frame` 与 `type_mask` 表达。
- `/xtdrone/iris_0/auto_takeoff_offboard/status`：`String`，queue 1，latched。
- Service clients：arming `CommandBool`、command `CommandLong`、set_mode `SetMode`、param/set `ParamSet`、param/pull `ParamPull`；均为代理，不注册服务。

### Parameters / Loop / Thread / State

- Parameters：vehicle type/id 来自 CLI positional；自动起飞的 prestream、高度容差/稳定期、各 timeout、最大高度、SITL failsafe 配置来自 private ROS params；Topic 基本由字符串硬编码拼接。
- Loop：主线程 30 Hz 调 `_update_auto_takeoff()` 后发布 `target_motion`。
- Thread：没有显式 lock；rospy 回调可更新 `target_motion`、frame、motion type、hover/自动起飞状态，主循环同时读取。
- 仲裁：所有 position/velocity/acceleration callback 最终覆盖同一个 `target_motion`；自动 handover 期间会拒绝普通 legacy motion callback；其余时间为“最后到达 callback 获胜”。
- 保存期：无限期。没有 `last_command_time`、source、epoch、TTL 或 stale 检测；上游退出后仍以 30 Hz 重发最后目标。
- HOLD：显式零速度边沿会把目标改成收到该边沿时的当前位置；自动起飞也有内部 hold。它们不是上游崩溃的自动兜底。

## 跨节点时间与 frame 约束

1. 感知 PointCloud2、Odometry、PointStamped、PoseArray 必须在同一 `map` 任务 frame 配对；不得把 Gazebo world、WTB map 和 MAVROS local 仅凭同名 `map` 当成数值相同。
2. target 握手的唯一强 identity 是顶层 `Header(seq, stamp, frame_id)`；heartbeat 不能改变它。
3. `stage_complete` 复用 Header：`seq` 是 blade ID、`frame_id` 是 FSM state、stamp 是事件时间；这不是几何 frame。
4. 多个 Bool/String/Float 数组是 latched 且无 timestamp/epoch，重启和跨任务复用依赖节点自身清理逻辑。
5. `Pose`/`Twist` XTDrone 命令没有 Header，因此 freshness 只能由进程外的发布器生命周期和桥内策略保证；当前桥没有 TTL。
