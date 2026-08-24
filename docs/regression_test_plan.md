# 重构回归测试计划

目标是在不驱动真实飞行器的前提下，先用固定输入比较“当前 baseline”和“重构版本”的消息级行为；通过后再进入 SITL 全链验证。本文只定义计划，本阶段不生成新 bag、不运行控制回放、不修改 recorder 配置。

## 核心方法

```text
冻结源码/参数/环境
  → 从 golden bag 只回放外部输入
  → 启动当前 baseline 节点
  → 记录 baseline 输出
  → 相同输入/参数启动重构版本
  → 记录 candidate 输出
  → 规范化 frame、相对时间和无关 ROS seq
  → exact / numeric / event / timestamp 四类比较
```

重要：不能直接 `rosbag play` 一个同时包含输入和算法输出的 bag，再启动同名算法 producer。必须制作“只含外部输入”的只读回放清单，或用 `--topics` 精确选择，避免 bag 与节点同时发布 `/wtb/*` 派生 Topic。

## 固定环境

- ROS Noetic、Python/C++依赖版本、catkin workspace 与 PX4/Gazebo 版本固定。
- `/use_sim_time=true`，回放 `/clock`。
- 保存 `rosparam dump`、CLI、launch args、Git SHA、消息 MD5、随机 seed。
- 禁止 baseline 与 candidate 同时连接同一个 XTDrone/MAVROS 控制出口；控制类测试使用隔离 namespace 或 recorder-only sink。
- 回放启动前清空 ROS master 上旧的 latched publisher；每个 case 使用新 ROS master 或确认所有节点退出。
- 算法有固定 seed 的保持固定；没有 seed 的组件先证明输出确定性，再判断能否 exact compare。

## 输入契约

| Input | Default topic/type | Replay rule | Required checks |
|---|---|---|---|
| LiDAR raw | `/livox/lidar` `livox_laser_simulation/CustomMsg` | 保留原始 stamp、frame、点顺序和频率 | raw 与 filtered 是双架构，不能用一方替代另一方 |
| LiDAR filtered | `/livox/lidar_filtered` `CustomMsg` | 若被测模块直接消费，则作为独立输入回放；否则由裁剪器从 raw 重算 | 裁剪配置与 max range 固定 |
| Odometry source | `/iris_0/mavros/vision_odom/odom` `Odometry` | 供 initial pose frame | 首帧原点和时间回退行为固定 |
| WTB odometry | `/wtb/odom` `Odometry` | 单节点组件测试可作为固定输入；全链测试应由 initial pose frame 重算 | frame=`map`、stamp 单调、pose/twist 完整 |
| MAVROS local pose/velocity/state | `/iris_0/mavros/local_position/{pose,velocity_local}`、`/iris_0/mavros/state` | PX4 adapter 隔离测试输入 | 保持与 WTB odom 的配对时序 |
| IMU | `/iris_0/mavros/imu/data` 或实际启动图确认后的权威 Topic | 新 golden bag 必须记录；当前主算法未直接消费，但用于完整定位/飞控输入基线 | type、frame、stamp、rate |
| TF | `/tf` | 保留动态变换和 stamp | 重放时避免 live TF producer 重复 |
| TF static | `/tf_static` | 保留 latched 静态变换 | frame tree 必须与 baseline 一致 |
| Mission/external events | stop、coarse ready、target ACK、stage complete 等 | 组件测试只回放其上游事件；全链由被测 producer 重算 | 明确哪些是 input，禁止回放同一被测节点的 output |

## 现有 bag 能力盘点

### 可用的部分基线

| Bag | Evidence | Suitable regression scope | Limitation |
|---|---|---|---|
| `bags/全程巡检_成功_1.bag` | 1080.632 s，约 816 MB；含 raw LiDAR、odom/TF、Mapping、tower、front geometry、Fermat、FSM、tower velocity | tower filter、front geometry、Fermat/target handshake、Mission 前半段事件顺序 | 未记录 filtered LiDAR、bbox/path/active pair/cmd_pose/raw PX4 setpoint；文件名不能替代完整叶片控制证据 |
| `bags/叶片巡检bag包/front_geometry_failure_20260818_103626.bag` | 736.556 s，约 614 MB；含 raw+filtered、tower/front/Fermat/FSM | failure-path、front geometry、双点云输入核对 | 同样缺少结构化 blade/PX4 outlet |
| `bags/各角度停机bag包/*.bag` | 多角度成功/失败样本 | tower/front/stop-angle 鲁棒性和事件边界 | 不是完整三叶片任务；`45度_3_成功.active` 是未完成文件，不纳入 golden set |

现有 bag 没有覆盖附件要求的全部输出，尤其无法验证 blade executor 到 final PX4 command。因此 Phase 2 前需要补一份新的“全接口 golden run”。当前已有 bag 仍可立即用于前半链回归，不应丢弃。

## 需要新增的 golden 记录集合

### Case G1：成功的塔筒→Hub 对齐

- 固定 raw/filtered LiDAR、odom、TF/static、MAVROS state。
- 必须到达 `alignment_complete=true`。
- 覆盖 tower model、stop 投票、Fermat 迭代、target identity/ACK。

### Case G2：front geometry 失败/边界

- 使用现有 failure bag 输入派生最小 replay。
- 验证不会错误 latch stop，或按原 baseline 的实际失败点保持一致。

### Case G3：单叶片完整执行

- 从 `BLADE_BBOX_BUILD` 到 `BLADE_RETURN`。
- 记录结构化 bbox、blade points、path arrays、active pair、stage complete、fault、cmd pose、raw PositionTarget。

### Case G4：三叶片 full pipeline

- 成功标准：Mission 到 `INSPECTION_FINISHED`，随后外部流程请求 `AUTO.LAND`，最终 `landed_state=1`、`armed=false`。
- `alignment_complete` 或单片 return 均不算 full-pipeline 成功。

### Case G5：控制故障注入

- 分别停止 point-pair、WTB odom、MAVROS local pose、tower velocity publisher。
- 隔离验证 stale 检测、fault、HOLD 与当前桥“最后指令继续重发”的 baseline。
- 在未实现 TTL 前不得把该 case 连接真实飞行器。

## 输出记录清单

附件要求的输出术语与实际 Topic 对应关系为：tower model、cloud_without_tower、climb stop、rotor normal、rotor plane、mission state、target pose、blade bbox、inspection path、active point pair、stage complete、fault、PX4 command；下表给出可执行的完整记录集合。

| Group | Topics / artifacts |
|---|---|
| Tower model | `/wtb/tower_profile/status`、`ready`、`reference`、`axis_reference`、`axis_reference_identity`、markers |
| Point cloud | `/wtb/current_cloud_world`、`/wtb/cloud_without_tower`、`/wtb/removed_tower_cloud`、`/wtb/occupied_cloud` |
| Climb stop | `/wtb/front_geometry_stop{,/candidate,/confirmed,/hub,/normal}`、`/wtb/climb/stop`、`stop_at_position` |
| Rotor geometry | `/rotor_normal`、`/rotor_plane_point`、`/fermat_hub`、`/hub_center`、`/blade_direction`、`/bri_points`、`oriented_rotor_normal`、`/rest_angle` |
| Mission | `/wtb/climb/fsm_state`、`current_blade_id`、`phase`、`target_*`、`geometry_converged*`、`alignment_complete`、`stage_complete`、`fault` |
| BBox/path | `/blade_bbox/state`、`/blade_points`、`/blade_inspection/paths`、`requested_path`、`active_point`、`active_point_pair` |
| Executor | `/blade_inspection/state`、`progress`、active flight/control/observation point、desired yaw、active speed |
| PX4 adapter | `/blade_px4_controller/status`、`target_local`、`px4_ready`、`/xtdrone/iris_0/cmd_pose_enu` |
| Final control | `/xtdrone/iris_0/cmd_vel_enu`、六个 bridge inputs、`/iris_0/mavros/setpoint_raw/local`、MAVROS state/extended state |
| Debug | `/rosout`、`/wtb/map_debug_info` 和必要 Marker；不把可视化序列作为唯一 pass/fail 条件 |

## 比较类型与默认容差

容差是“纯结构重构”的默认上限，不是算法调参许可。若 baseline 本身抖动大，应先做同版本重复回放估计自然方差，再单独批准放宽。

### 1. Exact comparison

以下应逐值相同或规范化后相同：

- Topic 名、消息 type/MD5、publisher latch、frame 语义。
- Mission FSM 状态序列、blade ID 序列、Fermat phase 序列。
- `target_identity.seq` 单调关系和 ACK 精确回显关系；不要求 wall-clock stamp 的绝对数值完全相同。
- `stage_complete.seq/frame_id` 事件序列及每 `(blade,state)` 仅一次。
- `BladeBBox.valid/stable/frozen/blade_id/status category`。
- path ID、face ID、direction、finalized、path version 的变化次数、InspectionPoint index 顺序。
- fault 是否出现、fault 归属阶段和终态。
- PositionTarget `coordinate_frame`、`type_mask` 与命令种类。

### 2. Numerical tolerance

| Quantity | Default tolerance |
|---|---|
| tower center/radius/reference | absolute `0.02 m`；同一确定性 replay 目标是更严格的 `1e-3 m` |
| point clouds | header/frame exact；先按 voxel key/XYZ 排序；点数 exact；对应点 `L∞ ≤ 0.01 m`。若顺序不稳定，用 1 cm voxel set equality |
| occupied cloud | 以当前 resolution `0.20 m` 量化后的 voxel key 集合 exact |
| hub / rotor plane point / target position | `0.02 m` |
| normal / blade direction | 夹角 `≤ 0.2°`，同时检查单位长度误差 `≤ 1e-4` |
| rest angle | 每片 `≤ 0.2°`，120°间隔和 blade 排序不变 |
| bbox origin/bounds/flight bounds | `0.02 m`；轴夹角 `≤ 0.2°` |
| inspection path / active pair | 对应点 `≤ 0.02 m`；点数与索引 exact |
| desired yaw / Pose yaw | `≤ 0.5°` |
| velocity command | 每轴 `≤ 0.02 m/s`、yaw rate `≤ 0.01 rad/s`；积分轨迹漂移另算 |
| local position command | 每轴 `≤ 0.03 m`，且最大单步跳变不增大 |

### 3. Event comparison

- 比较事件有向序列，而不是只比较最终值。
- 允许 heartbeat/状态 dashboard 的重复数量受调度影响；先折叠连续相同 payload。
- 不折叠 `target_identity` 与 ACK：必须按 identity 分组，验证每个 target 的 pose 不漂移、ACK 只匹配 active identity、ACK 后才使用新 occupancy。
- stop/confirmed/coarse-ready 应只有 false→true 的单调 latch 行为。
- `geometry_converged=true` 必须先于 final ACK；`alignment_complete=true` 必须后于 final ACK。
- 每个 blade 的九个 stage complete 顺序必须 exact。
- `INSPECTION_FINISHED` 与 landing 事件分别验证。

### 4. Timestamp comparison

- 输入 Header stamp：逐消息 exact。
- 派生数据如果语义是“继承输入”，必须 exact 等于对应输入 stamp。
- target/stage 等以 `rospy.Time.now()` 创建的事件：比较相对触发时间，而非 bag 绝对序号。
- 默认调度容差：感知 10 Hz 事件 `±0.12 s`；5 Hz Fermat/停机角 `±0.25 s`；20/30 Hz controller `±0.08 s`。
- 关键先后关系零容忍：completion 不得早于 state entry，target 后地图必须晚于 ACK/reach time，active point stamp 必须晚于当前 Mission state entry。
- 任何未来时间超过当前允许的 `0.1 s` 均为失败。

## 分层执行顺序

### L0：静态契约

- `python3 -m py_compile` 对九个脚本做语法检查。
- 运行现有 `scripts/tests/` 单元测试。
- 从源码/ROS master 比较 Topic/type/queue/latch/service 是否与 `runtime_contract.md` 一致。
- 不启动 Gazebo，不发运动命令。

### L1：纯函数/消息单测

- tower 拟合/剔除、front geometry vote、target identity、stage complete 校验、point-pair freshness、offset guard。
- 对大文件拆分前先给拟移动函数建立输入输出 fixture。

### L2：单节点 rosbag replay

- 每次只启动一个被测 producer。
- 上游 Topic 从 bag 回放，下游全记录到隔离 namespace。
- baseline 与 candidate 各至少回放两次；先验证 baseline 自一致性。

### L3：感知/任务子链

- `Mapping → tower filter → front geometry → Fermat`。
- `bbox planner → path generator → executor`，PX4 adapter 替换成 recorder sink。
- 检查闭环事件时，用明确的 synthetic ACK/odom，不连接真实桥。

### L4：SITL 全链

- 完整当前 launch，记录所有 required outputs。
- 先 inspection-only，再 full-pipeline landing。
- 对比轨迹、最小距离、状态时序、控制交接和终态。

### L5：故障/安全回归

- 仅在 SITL；断开 publisher、冻结 `/clock`、制造 stale point/odom、注入第二控制 publisher。
- TTL 后续若实现，必须新增“过期时间内保持原行为、过期后切 HOLD”的精确测试。

## Pass / Fail 标准

一次纯结构重构可接受，必须同时满足：

1. 接口、latch、frame、identity 和状态序列无未经批准的变化。
2. 所有数值在上表容差内，且同版本重复回放的方差未扩大。
3. 无新增 fault、stale、frame mismatch、控制冲突或目标跳变。
4. 所有原有 unit tests 通过；新增的被拆模块 contract tests 通过。
5. G3 单叶片完整，G4 达 `INSPECTION_FINISHED`；若声明 full-pipeline 成功，还必须完成 AUTO.LAND、landed、disarm。
6. 控制 publisher 交接期间无 position/velocity 并发源；final raw setpoint 频率不中断且类型切换符合 baseline。

任一关键 identity、控制 mask、FSM 顺序、fault 终态变化都直接判 Fail，不用数值容差掩盖。

## 当前执行前置缺口

- 自动 recorder 缺少 blade bbox/path/active pair/cmd pose/raw PositionTarget。
- fault Topic 配置名与源码默认不一致。
- 现有 full-named bag 不能证明完整叶片控制输出等价。
- IMU 未在当前 recorder 清单中。
- 尚无统一 comparison tool；后续应先实现只读比较器，不修改算法节点。
- Phase 1 的现有测试基线为 `unittest discover` 发现 26 项、23 项通过、3 项导入/收集错误；自定义 runner 中 tower filter 测试通过，target handshake 因旧 fixture 缺少 `pending_fault` 而失败。具体漂移见 `RF-017`。

这些缺口先记录，不在 Phase 1 修改配置或代码。
