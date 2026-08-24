# 控制权审计

审计范围是当前自动任务主链，以及 `src/` 和 `scripts/` 根目录内可直接到达 XTDrone/MAVROS 控制接口的实现。历史测试/演示子目录不属于当前自动启动链，但运行它们时仍可能成为额外控制源。

## 结论

当前系统在 Mission 层试图实现单一控制所有者：塔筒阶段由 `tower_profile_velocity_climb` 发布速度，叶片活动阶段由 `blade_flight_point_px4_controller` 发布位置，交接时前者先发零速并注销 publisher，后者再延迟创建 publisher。

但最终桥 `multirotor_communication` 同时接受六个无 source/epoch/timestamp 的运动 Topic，并把最后到达的 callback 覆盖到一个 `target_motion` 槽中，再以 30 Hz 无限重发。因此“上层 publisher 单一化”目前是约定和运行时检查，不是桥层强制仲裁。

## 控制源清单

### 当前自动主链

| Source | Command topic | Kind | Active condition | Stop/release behavior |
|---|---|---|---|---|
| `tower_profile_velocity_climb` | `/xtdrone/iris_0/cmd_vel_enu` | ENU velocity + yaw rate | `TOWER_CLIMB`、Hub hold/alignment，直到最终 alignment | 交接前约 0.5 s 零速度；随后 `unregister()`，不可恢复 |
| `blade_flight_point_px4_controller` | `/xtdrone/iris_0/cmd_pose_enu` | ENU position + yaw | 九个 blade active Mission states | 非 active 状态释放 publisher；故障时若已持有则先发当前 local pose HOLD，再等 Mission 退出 |
| `multirotor_communication` 内部自动起飞 | 内部直接更新 `target_motion` | raw takeoff/position HOLD | 一键起飞 state machine 期间 | handover 期间拒绝普通运动 callback；完成后恢复接受 |
| legacy `/xtdrone/iris_0/cmd` | mode/arming/land 命令 | 飞行模式/解锁/命令 | 非自动 handover，DISARM 特例始终可用 | 字符串命令由桥处理，不直接参与 position/velocity 单槽之外的 setpoint 计算 |

### 当前源码中未进入自动主链的潜在来源

- `scripts/` 根目录未发现第三个直接发布上述 XTDrone/MAVROS运动 Topic 的主脚本。
- `scripts/前期测试脚本/`、`scripts/演示视频/` 中存在旧速度/位置控制器。若人工同时启动，它们可与主链冲突；这也是 PX4 controller 检查六个 XTDrone motion Topic publisher 的原因。
- `src/` 当前未发现另一条直接发布 `/iris_0/mavros/setpoint_raw/local` 的业务实现；桥源码注释也声明自身应是唯一 raw setpoint publisher。

## 十四项审计回答

### 1. 当前有哪些控制源？

主链是塔筒速度 owner、叶片位置 owner、桥内自动起飞/hover、legacy `/cmd`。桥还暴露 FLU/ENU 的 position、velocity、acceleration 六个输入，任何外部节点都可成为控制源。

### 2. 哪些节点可以发送位置命令？

- 主链：`blade_flight_point_px4_controller` → `/xtdrone/iris_0/cmd_pose_enu`。
- 桥内自动起飞/hover：直接构造 position `PositionTarget`。
- 接口层还接受任意 `/cmd_pose_flu`、`/cmd_pose_enu` publisher。

### 3. 哪些节点可以发送速度命令？

- 主链：`tower_profile_velocity_climb` → `/xtdrone/iris_0/cmd_vel_enu`。
- 接口层还接受任意 `/cmd_vel_flu`、`/cmd_vel_enu` publisher。
- 历史测试/演示脚本中存在其他速度 publisher，但自动配置不启动它们。

### 4. 哪些节点可以发送加速度命令？

桥暴露 `/cmd_accel_flu` 和 `/cmd_accel_enu`，理论上任意 publisher 可发送 `Twist`。当前自动主链没有加速度命令 producer。桥 callback 的关键字与 `construct_target` 形参疑似不匹配，接口可能一调用就抛 `TypeError`，见 `RF-001`。

### 5. 是否可能同时发布？

可能。

- ROS 不限制不同节点同时向六个输入 Topic 发布。
- 正常主链通过 publisher 生命周期避免 tower velocity 与 blade position 并存。
- 交接、节点重启、历史脚本人工启动或 ROS master 查询失败时仍可能出现并发源。
- 叶片 controller 每秒扫描六个 Topic 的 publishers；发现其他节点时 fault，但这不是原子仲裁，检查与发布之间仍有竞态。

### 6. 最后控制仲裁在哪里发生？

`multirotor_communication.Communication` 的各运动 callback。它没有显式优先级表；除自动起飞 handover 会拒绝普通 motion callback 外，**最后执行的 callback 覆盖 `self.target_motion`，最后到达者获胜**。之后桥只有一个 raw publisher。

### 7. `target_motion` 如何更新？

- position callback 设置 `coordinate_frame`、`motion_type=0`，从 Pose 构造 PositionTarget。
- velocity callback 先做零速度→hover 边沿判断；非 hover 时 `motion_type=1`，构造 velocity target。
- acceleration callback 预期 `motion_type=2`，但当前参数名疑似错误。
- `/cmd`、auto takeoff、hover 也可替换该对象。
- 更新是整对象赋值；没有 source ID、generation 或锁。

### 8. 最后一个命令会保存多久？

理论上无限期，直到另一个 callback 覆盖、进程退出或飞控模式改变。桥主循环每 1/30 s 重发当前对象，没有基于消息到达时间的过期条件。

### 9. 上游 Node 崩溃后会发生什么？

- ROS publisher 连接会消失。
- 桥不会因此清空 `target_motion`，仍以 30 Hz 重发上游最后一次命令。
- 若最后命令是位置，PX4通常继续追踪/保持该位置。
- 若最后命令是非零速度，可能持续飞行；风险显著高于 stale position。
- 叶片 controller 的本地 fault/HOLD 只在其自身仍运行并检测到问题时有效，无法覆盖“它已崩溃”的情况。

### 10. 是否存在 stale command 检测？

- 上游内部有：tower owner 检查 odom/cloud/reference freshness；executor 检查 pose/cloud/path；PX4 controller 检查 pose/point-pair freshness。
- 最终桥没有：它不知道最后一次命令的到达时间，也不检查 publisher 是否仍存在。

### 11. 是否存在 command TTL？

不存在桥层 TTL。`target_motion` 没有 expiry、last command time 或 heartbeat owner。为桥增加 TTL 属于 Phase 2 安全设计，不在本阶段实施。

### 12. 是否存在 HOLD？

存在多种局部 HOLD，但没有统一语义：

- tower FSM Hub 状态发布零速或纠偏速度。
- tower→blade 交接先发零速 burst。
- PX4 controller prestream/fault/disable 时可发布当前 MAVROS local pose。
- bridge 的显式零速度边沿会调用 `hover()`，把当前 pose 写成 position target。
- auto takeoff 有内部 prestream/hold。

这些 HOLD 没有共同的 owner/epoch/TTL，不能视为系统级 crash fallback。

### 13. 是否存在零速度兜底？

存在但覆盖不完整：

- tower owner shutdown/交接可发零速度 burst。
- bridge 收到显式零 velocity 时转 position hover。
- 上游无机会发送零速度时（kill -9、异常退出、网络断开），桥不会自动产生零速度/当前位置 HOLD。

### 14. 不同控制器如何完成控制权交接？

当前正常路径：

```text
Fermat final target ACK
  → alignment_complete
  → tower owner release_tower_motion()
       0.5 s 发布 Twist() → unregister cmd_vel_enu
  → Mission=BLADE_WAIT_READY
  → 几何/点云/px4_ready 全部门控
  → Mission=BLADE_BBOX_BUILD
  → Mission=BLADE_APPROACH
  → blade PX4 controller 检查六个 Topic 无其他 publisher
  → 延迟创建 cmd_pose_enu publisher
  → 当前 pose prestream 2 s
  → OFFBOARD/armed 门满足后追踪 active point
```

该交接缺少桥层 owner token/ack。`unregister` 到 ROS master 状态更新、冲突扫描和新 publisher 创建之间存在时序依赖；但正常代码路径已经尽量避免两个主 publisher 同时存在。

## 控制接口矩阵

| Bridge input | ROS type | PX4 coordinate frame | PositionTarget mask | Main-chain producer |
|---|---|---|---|---|
| `cmd_pose_enu` | `geometry_msgs/Pose` | 1 (`LOCAL_NED` 语义由 MAVROS转换) | ignore V/A/yaw-rate | blade PX4 controller |
| `cmd_pose_flu` | `Pose` | 9 | ignore V/A/yaw-rate | 无 |
| `cmd_vel_enu` | `Twist` | 1 | ignore P/A/yaw | tower FSM owner |
| `cmd_vel_flu` | `Twist` | 8 | ignore P/A/yaw | 无 |
| `cmd_accel_enu` | `Twist` | 1 | ignore P/V/yaw | 无；疑似不可用 |
| `cmd_accel_flu` | `Twist` | 8 | ignore P/V/yaw | 无；疑似不可用 |

输入 Pose/Twist 都没有 Header。桥发布的 PositionTarget 也没有显式设置/刷新 `header.stamp`。因此仅凭 bag 不能从消息本身恢复 source、生成时间和有效期。

## 现有安全措施

- raw MAVROS setpoint 预期只有 bridge 一个 publisher。
- blade PX4 controller 只支持一个 backend (`xtdrone_pose`) 和 latest pair，减少兼容分支。
- blade PX4 controller 进入 active 前和运行中每秒检查六个 XTDrone motion Topic 的外部 publishers。
- Mission 状态切换会清空旧 point pair，要求新 stamp 晚于 state entry。
- map→local offset 有时间配对、中值估计、残差计数与故障 HOLD。
- 过远目标、无效 frame、stale inputs 会 fail closed 并向 Mission owner 上报 fault。
- 默认不自动 arm；OFFBOARD 可以自动请求。

## 高风险边界

1. **桥无 TTL**：stale velocity 可无限重发，是最高安全风险。
2. **最后到达者仲裁**：没有 source priority/ownership token，控制权约定无法在桥层证明。
3. **无锁共享状态**：callback 与 30 Hz loop 并发读写 `target_motion` 及相关字段；Python 对象赋值本身通常原子，但多字段更新不是事务。
4. **无 Header 命令**：无法在桥层判断 timestamp、run identity 或消息乱序。
5. **故障语义分散**：HOLD、zero、publisher release、mode switching 分别由不同层实现。
6. **可观测性不足**：当前自动 bag 未记录 `cmd_pose_enu` 和 final raw setpoint，无法完整回放控制权交接。

## 后续设计输入（仅记录，不实施）

若进入 Phase 2，应先写独立安全设计和回归验收，再考虑：单一 bridge owner token、source/epoch、收到时间、TTL、过期到当前 pose HOLD、控制权切换 ACK、桥层冲突拒绝以及 position/velocity 不同 TTL。任何实现都可能改变飞行行为，不能作为普通清理顺手完成。

