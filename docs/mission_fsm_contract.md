# Mission FSM 行为契约

本文从当前代码恢复实际运行状态机，不提出新的状态设计。主依据为 `tower_profile_velocity_climb.py`，并记录 path generator、stage executor、PX4 controller 的镜像与局部状态。

## 状态所有权结论

- **唯一 Mission State owner**：`tower_profile_velocity_climb`。
- 权威输出：latched `std_msgs/String /wtb/climb/fsm_state`。
- 唯一的 Mission 转移发生在 owner 的 `transition()` / `update_fsm()`；叶片 executor 只发布 `stage_complete` 或 `fault`，不能选择下一状态。
- `blade_control_flight_point_generator`、`blade_bbox_inspection_flight_controller`、`blade_flight_point_px4_controller` 和 bbox planner 都只是订阅并镜像该 String。
- executor 内部虽有同名 local state、`WAIT_FOR_PATH`、`WAIT_YELLOW_EXTENSION`、`PAUSED`、`ERROR` 等，但当前主链路中以 master state 为门；start/pause/resume/stop handler 未注册为 ROS service。

## 权威 Mission 状态顺序

```text
TOWER_CLIMB
  → HUB_ESTIMATION_HOLD
  → HUB_ALIGNMENT ↔ HUB_DISTANCE_HOLD
  → BLADE_WAIT_READY
  → BLADE_BBOX_BUILD
  → BLADE_APPROACH
  → BLADE_YELLOW
  → BLADE_YELLOW_TO_RED
  → BLADE_RED
  → BLADE_RED_TO_PURPLE
  → BLADE_PURPLE
  → BLADE_PURPLE_TO_BLUE
  → BLADE_BLUE
  → BLADE_RETURN
       ├─ 下一叶片 → BLADE_BBOX_BUILD
       └─ 全部完成 → INSPECTION_FINISHED

BLADE_BBOX_BUILD 或任一叶片活动状态 + fault → INSPECTION_ERROR
```

`HUB_ALIGNMENT`、`HUB_DISTANCE_HOLD` 可因 target 更新、陈旧或位置偏离回退；它们不是严格单向链。

## 每个 Mission State 的实际契约

表中 owner 均为 `tower_profile_velocity_climb`；“输出”列同时列出镜像节点在收到状态后的行为。

| State | Entry condition / input event | Active behavior / output | Exit condition / next | Timeout | Failure behavior |
|---|---|---|---|---|---|
| `TOWER_CLIMB` | 节点启动后的初态 | owner 30 Hz 发布 `cmd_vel_enu`，以点云/塔 profile 控制距离、上升和 yaw；front geometry 仅在此状态检测 | latched `/wtb/climb/stop=true` → `HUB_ESTIMATION_HOLD` | 输入 freshness 1 s；无总状态时限，`--duration=0` 表示不限 | odom 丢失或 cloud/reference 均陈旧时当前周期不产生有效运动计算，保持/零输出逻辑由 owner 执行；不会直接进入 `INSPECTION_ERROR` |
| `HUB_ESTIMATION_HOLD` | climb stop latch | owner 发布零速度 HOLD；Fermat 等 coarse geometry/新 occupancy；generator/executor/PX4 禁用 | 收到稳定、identity 合法且新鲜 target → `HUB_ALIGNMENT` | owner target freshness 1 s；Fermat session 600 s | Fermat 可进入 `FAILED_HOLD`，但没有直接转换成 Mission fault Topic；Mission 可能继续停留 |
| `HUB_ALIGNMENT` | 相同 target identity/pose 连续确认 3 次 | owner 将位置/yaw误差转换成 `cmd_vel_enu`；到位后回显完整 target Header | 位置误差≤0.20 m、yaw≤5° 连续 15 个 30 Hz 周期 → ACK 并进入 `HUB_DISTANCE_HOLD`；target 陈旧 → `HUB_ESTIMATION_HOLD` | target freshness 1 s；无独立 state timeout；Fermat 每个 target 等待 180 s | 新 target/不合法 identity 会清理候选或回退；无 Mission error transition |
| `HUB_DISTANCE_HOLD` | 已对当前 target 发送 ACK | owner 对 target 保持；每 0.5 s 幂等重发同一 ACK | 新编号 target 或离开 0.5 m hold 容差 → `HUB_ALIGNMENT`；target 陈旧 → `HUB_ESTIMATION_HOLD`；`alignment_complete=true` 且曾 ACK → `BLADE_WAIT_READY` | 同上 | 同上；最终切换前 owner 发约 0.5 s 零速并永久注销 velocity publisher |
| `BLADE_WAIT_READY` | 最终 target 已确认且 tower control 已释放 | owner 等待 `alignment_complete`、`geometry_converged`、rest angles、blade id、hub/normal/directions/BRI、新鲜 odom/cloud、`px4_ready` | 全部门控成立 → `BLADE_BBOX_BUILD` | odom/cloud 默认 1 s freshness；无总等待时限 | 只等待，不自动 fault；此时无塔筒 motion publisher，叶片 position publisher 尚未创建 |
| `BLADE_BBOX_BUILD` | 第一片 ready 或上一片 return 完成后切换 blade | executor 等待对应 `BladeBBox.valid` 且横截面稳定 1.5 s，发布 transition start | executor 发 `stage_complete(seq=blade, frame_id=BLADE_BBOX_BUILD)`，owner 校验后 → `BLADE_APPROACH` | pose 默认 3 s；BBOX_BUILD 本身无硬截止 | executor 在该状态的外部 fault 会使 owner → `INSPECTION_ERROR`；普通 bbox 未就绪只持续等待 |
| `BLADE_APPROACH` | 已验证 BBOX_BUILD completion | generator 请求/发布 `approach_blade`；executor 发布活动点对；PX4 controller 创建 `cmd_pose_enu` publisher、prestream 后接管 | 当前 finalized path 完成并发合法 `stage_complete` → `BLADE_YELLOW` | executor stage input grace 默认 5 s、pose/path 3 s、cloud 5 s；PX4 points/pose 1 s | executor/PX4 发 `/wtb/blade_inspection/fault` → owner `INSPECTION_ERROR` |
| `BLADE_YELLOW` | approach completion | live rolling `yellow` 路径；要求新鲜 cloud；保存实际观察点用于展向修正 | 路径最终完成；executor 尝试 freeze bbox 并发 completion → `BLADE_YELLOW_TO_RED` | 同 active 状态；rolling prefix 未 finalized 时可等待追加 | 数据陈旧、跳变/重连失败、PX4 fault → `INSPECTION_ERROR` |
| `BLADE_YELLOW_TO_RED` | yellow completion | frozen bbox 下执行 `transition_yellow_to_red` | completion → `BLADE_RED` | frozen 阶段不要求 cloud 新鲜，但要求 bbox valid+frozen；path/pose timeout 仍有效 | 同上 |
| `BLADE_RED` | 前一转场 completion | 执行 `red` | completion → `BLADE_RED_TO_PURPLE` | 同上 | 同上 |
| `BLADE_RED_TO_PURPLE` | red completion | 执行 `transition_red_to_purple` | completion → `BLADE_PURPLE` | 同上 | 同上 |
| `BLADE_PURPLE` | 前一转场 completion | 执行 `purple` | completion → `BLADE_PURPLE_TO_BLUE` | 同上 | 同上 |
| `BLADE_PURPLE_TO_BLUE` | purple completion | 执行 `transition_purple_to_blue` | completion → `BLADE_BLUE` | 同上 | 同上 |
| `BLADE_BLUE` | 前一转场 completion | 执行 `blue` | completion → `BLADE_RETURN` | 同上 | 同上 |
| `BLADE_RETURN` | blue completion | 执行 `return_to_hub_front` | completion：若 `current_blade_id < inspection_blade_count`，blade++ → `BLADE_BBOX_BUILD`；否则 → `INSPECTION_FINISHED` | 同上 | 同上 |
| `INSPECTION_FINISHED` | 最后一片 return completion | owner 发布 latched state；executor/PX4 禁用 | 终态，无内部 next | 无 | **不会自动落地**；当前批处理 runner 在 full-pipeline 成功条件中另行请求 `AUTO.LAND` 并验证落地/解锁状态 |
| `INSPECTION_ERROR` | BBOX_BUILD/active blade state 收到非空 fault | owner 发布 latched state；executor 镜像并停止推进；PX4 离开 active set 后释放 publisher | 终态，无内部恢复 | 无 | 依赖外部 runner/人工处理；Mission FSM 不自动 landing |

## Hub/Fermat 子状态机

该子状态属于 `blade_inspection_pipeline_not_import`，不拥有 Mission State，但会阻塞 Mission 的 Hub 阶段。

| Phase | Entry | Exit / next | Timeout / failure |
|---|---|---|---|
| `WAIT_CLIMB_STOP` | Fermat 启动且要求 stop | stop true → reset session → `WAIT_COARSE_GEOMETRY` | 无 |
| `WAIT_COARSE_GEOMETRY` | stop 已 latch | coarse ready + normal + plane + 新鲜 odom → 锁定 normal/search origin → `WAIT_NEW_OCCUPANCY_MAP` | session 总计 600 s → `FAILED_HOLD` |
| `WAIT_NEW_OCCUPANCY_MAP` | coarse ready 或 target ACK 后 | 只接受 revision 更大且 stamp 晚于 reach time 的非空 occupancy → `SEARCHING_BRI` | 5 s 后只告警；不会单独失败；受 session timeout |
| `SEARCHING_BRI` | 有合法新地图 | 搜索成功且未收敛 → 发布新 target、`WAIT_TARGET_REACHED`；收敛 → 发布 final target、`WAIT_FINAL_TARGET_REACHED` | 连续搜索失败 30 次或 8 次外迭代仍未收敛 → `FAILED_HOLD` |
| `WAIT_TARGET_REACHED` | 发布 refinement target | 收到精确 ACK → 记录 reach revision/time → `WAIT_NEW_OCCUPANCY_MAP` | 180 s → `FAILED_HOLD` |
| `WAIT_FINAL_TARGET_REACHED` | geometry_converged 后发布 final target | 精确 ACK → `alignment_complete=true`、`GEOMETRY_CONVERGED` | 180 s → `FAILED_HOLD` |
| `GEOMETRY_CONVERGED` | final ACK | 终态；heartbeat/重复 ACK 不再改变状态 | 无 |
| `FAILED_HOLD` | 任一 fail closed 条件 | 终态；清 active target，ready/converged/alignment=false | 当前没有强类型 fault 连接 Mission owner |

## PX4 controller 局部状态

这些状态只描述控制器接管过程，不得用来代替 Mission State。

| Phase | Entry / output | Exit | Failure |
|---|---|---|---|
| `DISABLED` | Mission 非 active；publisher 不存在或被释放 | active Mission + 输入 ready + 无冲突 → 创建 publisher、`PRESTREAM` | 输入未就绪仅等待 |
| `PRESTREAM` | 以当前 local pose HOLD，默认 2 s | 需要 OFFBOARD → `WAITING_OFFBOARD`；否则按 armed 状态继续 | active 输入在已接管后陈旧会 fault |
| `WAITING_OFFBOARD` | 连续发 setpoint；默认自动请求 OFFBOARD | PX4 mode=OFFBOARD → armed 检查 | service 失败会重试；没有独立总 timeout |
| `WAITING_ARM` | 连续发 setpoint；默认 `auto_arm=false` | 已 armed → `ACTIVE` | 持续等待；无总 timeout |
| `ACTIVE` | 平滑移动 Pose setpoint，按 control point 算 yaw | 到达半径/yaw并保持 1 s → `ARRIVED`；新点又可回 `ACTIVE` | stale、frame/offset、过远目标、控制冲突 → `ERROR` 并上报 fault |
| `ARRIVED` | 继续发布到达目标 | 新活动点 → `ACTIVE` | 同上；该状态不产生 `stage_complete` |
| `ERROR` | 故障锁存；若已有 publisher，以当前 local pose HOLD | 等 Mission 离开 active state 后 disable/清理 | 不自动恢复当前阶段 |

## 消息协议的真实语义

显式检查项：`String`、`Header.seq`、`Header.frame_id`、`timestamp`、`latch`、`target_identity`、`target_reached_id`、`stage_complete`、`fault`。在当前实现中，“timestamp”具体落在 ROS `Header.stamp` 或节点的本地接收/状态进入时间上；无 Header 的 String/Bool 不具备该字段。

### `/wtb/climb/fsm_state` — `std_msgs/String`, latched

- payload 是唯一权威状态名。
- 无 Header、时间戳、run ID、epoch 或版本。
- 新订阅者会立即收到最后状态；是否属于本轮只能由进程生命周期和本地重置推断。

### `target_identity` / `target_reached_id` — `std_msgs/Header`

- `seq`：Fermat target 业务编号，非 ROS 传输序号。
- `stamp`：target 创建时间，也是不可变 identity 的一部分。
- `frame_id`：几何 frame，默认 `map`。
- ACK 必须逐字段精确回显；只回显 `seq` 不够。
- target pose 以 heartbeat 重发，但 stamp 不变；identity latched，pose 本身不 latch。
- 零 Header 是显式 invalidation。

### `stage_complete` — `std_msgs/Header`, non-latched

- `seq`：当前 blade ID。
- `frame_id`：完成时的 Mission State 字符串，**不是坐标 frame**。
- `stamp`：完成事件时间。
- owner 只接受：blade/state 匹配、stamp 不早于 state entry、age 在 `[-0.1, 2.0] s`。
- executor 对 `(blade_id, state)` 去重；切换 master state 时清去重 key。

### `fault` — `std_msgs/String`, non-latched

- executor 与 PX4 controller 默认共用 `/wtb/blade_inspection/fault`。
- 无时间戳、source、severity、run ID；owner 只在 `BLADE_BBOX_BUILD` 或 active blade state 消费为终止事件。

## 镜像状态

| Node | Mirrored state | Actual authority/use |
|---|---|---|
| `front_geometry_climb_stop` | `_fsm_state` String | 只决定是否处理 `TOWER_CLIMB` |
| `blade_bbox_inspection_planner` | Mission String + `planner_enabled` | 只作为感知/规划门；不能转移 Mission |
| `blade_control_flight_point_generator` | `master_state`、`master_blade_id` | State→path ID 映射和缓存重置 |
| `blade_bbox_inspection_flight_controller` | `master_state`，local `state` 通常复制它 | 执行段、报告 complete/fault；不能选择 next |
| `blade_flight_point_px4_controller` | `master_state`、`master_state_entered` | 只在 active set 创建/维持运动 publisher；切状态清除旧点 |

## 承担隐式状态作用的变量

| Variable/event | Owner | Hidden state role |
|---|---|---|
| `stop_latched` | front geometry、Fermat、Mission owner 各有副本 | 从 climb 域永久切到 hub 域；Bool 无 identity |
| `ready` / `target_ready` | tower filter、Fermat | 区分资源存在与当前业务目标有效；常为 latched Bool |
| `geometry_converged` + `alignment_complete` | Fermat | “几何已算出”和“最终目标已到位”是两个不同阶段 |
| `target_candidate` / `accepted_target` / `target_switch_pending` | Mission owner | target 确认、不可变性和切换中的子状态 |
| `tower_motion_released` | Mission owner | 不可逆控制权交接；比 Mission String 更直接决定 velocity publisher 是否存在 |
| `valid/stable/frozen` | bbox planner/message | BBOX 生命周期；yellow 后 frozen 取代 cloud freshness |
| `finalized` | `InspectionPath` | rolling prefix 结束不代表阶段结束；只有 finalized 且最后点完成才发 completion |
| `completed_stage_key` | executor | 事件去重状态 |
| `fault_latched` / `enabled` | PX4 controller | 控制器是否仍持有 publisher，以及是否允许本状态重试 |
| `hover_flag` / `motion_type` / auto-takeoff state | bridge | 决定 PositionTarget type mask 与命令来源；独立于 Mission FSM |

## 关键边界

1. `String` FSM 是当前唯一 owner contract，但缺少 epoch/stamp；改成强类型消息属于后续高风险协议重构，本阶段不做。
2. Hub target 和 blade stage 都形成跨节点反馈环；回放测试必须保留事件时间与 latch 行为，不能只比较最终值。
3. `geometry_converged` 不是 Mission 可以进入 blade 的充分条件；还需 final target ACK、`alignment_complete` 以及其他 geometry/PX4/cloud ready。
4. `INSPECTION_FINISHED` 只代表叶片任务完成，不代表 `AUTO.LAND`、落地或 disarm。
