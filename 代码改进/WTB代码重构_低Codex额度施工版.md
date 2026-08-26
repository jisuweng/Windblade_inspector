# WTB 代码重构：低 Codex 额度施工版

> **目标**：在有限 Codex 周额度内，优先完成影响系统长期可维护性的核心重构。  
> **使用方式**：本文件不是让 Codex 一次性执行。每个 `Ticket` 必须在**新的 Codex 对话**中单独执行，完成后 Git commit，然后停止。  
> **核心原则**：Codex 只做施工，不承担项目总体架构决策。发现超出当前 Ticket 的问题，只记录到 Follow-up，不得顺手处理。
> **2026-08-26 修订**：Blade 后续生产 Core 以 C++ 为目标；已抽出的 Python `BladeBBoxTracker` 仅作为迁移参考与 A/B 基线，不再继续投资 Python Core 重构。

---

# 0. 本周目标与优先级

## 0.1 本周必须完成的“核心重构”

如果额度有限，优先保证下面 5 条主线完成：

```text
A. Tower Python 主链退出
B. 正式 ROS 控制接口形成
C. wtb_control 不再是逻辑巨类
D. Blade ACTIVE 感知 / 规划 Core 直接迁入 C++，Python 退为参考实现
E. 一次完整系统回归
```

完成这五条以后，系统就已经从：

```text
科研脚本 + 新旧混合
```

进入：

```text
Mapping
→ Perception
→ Planning
→ Mission
→ Control
```

的稳定工程结构。

---

## 0.2 本周可以延期的工作

如果 Codex 额度不足，下列内容可以下周继续，不阻塞架构主体：

```text
- 大规模 package 搬家
- 所有 topic 一次性重命名
- README 全量润色
- 所有 visualization 重构
- 极致性能优化
- 完整 Safety package 化
- 所有旧代码物理删除
- 目录美化
- 非关键 utils 清理
```

---

# 1. Codex 总使用策略

## 1.1 一个 Ticket = 一个 Codex 对话

禁止：

```text
同一个 Codex 对话连续执行：
Tower → Interface → Control → Blade
```

推荐：

```text
Ticket A1
↓
完成
↓
Git Commit
↓
关闭对话

Ticket A2
↓
新 Codex 对话
```

原因：

```text
减少上下文累积
减少重复分析
减少无关历史 token
减少 Agent 自由探索
```

---

## 1.2 不让 Codex 每次读取完整架构总纲

仓库根目录建议建立：

```text
AGENTS.md
```

Codex 每轮只需要读取：

```text
AGENTS.md
+
本 Ticket 指定文件
```

完整路线图：

```text
代码改进/WTB系统架构调理与代码重构主线.md
```

只供人工和架构审查使用。

---

# 2. 建议的 `AGENTS.md`

> **Ticket 00 完成以后，后续所有 Codex 任务都只引用本文件。**

```markdown
# WTB Repository Rules

## Architecture

1. `wtb_control` is the sole owner of formal flight command publication.
2. Do not reimplement legacy tower/blade controllers.
3. Raw and filtered point clouds are intentionally separate.
4. Algorithm/Core classes must not publish ROS messages.
5. RViz Marker/MarkerArray must never be a formal control input.
6. Mission decides WHAT to do; Control decides HOW to execute the current reference.
7. Perception must not directly control the vehicle.
8. Internal algorithms should use direct function calls; do not create ROS topics for same-process pipeline steps.
9. State ownership must be unique.
10. Managers coordinate modules; they do not implement low-level algorithms.
11. For Blade, ACTIVE Python algorithms are migration references only; the final production Perception/Planning Core is C++.
12. Code classified as `LEGACY_UNUSED` must not be migrated, modernized, or tested unless a later deletion ticket explicitly requires verification.

## Refactoring Rules

1. Do not change algorithm behavior unless the ticket explicitly requests it.
2. Do not change thresholds during structural refactoring.
3. Do not optimize performance unless explicitly requested.
4. Do not rename unrelated topics/frames.
5. Do not modify modules outside the ticket scope.
6. If an unrelated problem is discovered, record it as `FOLLOW-UP` and continue.
7. Never enter the next roadmap phase automatically.
8. When ticket acceptance criteria are met, STOP.

## Control

1. There must be exactly one formal flight command publisher.
2. Tower/Hub/Blade controllers return `ControlReference`; they do not publish directly.
3. Command limiting belongs in one shared limiter.
4. Visualization messages are output-only.

## Testing Budget

Unless the ticket overrides this:

- Maximum 2 builds.
- Maximum 1 relevant unit-test run.
- No full rosbag replay.
- No performance profiling.
- Fix only build/test failures caused by the current ticket.

## Completion Report

At the end of every ticket report only:

1. Files changed.
2. Responsibilities moved.
3. Behavior changed: YES/NO.
4. Build result.
5. Test result.
6. Follow-ups.
7. Suggested commit message.

Then STOP.
```

---

# 3. 推理档位建议

这里不追求“模型越强越好”。

## `LOW`

适合机械性任务：

```text
- 移动代码
- 新建 struct
- 修改 CMake
- message 类型替换
- 参数搬迁
- 简单单元测试
- 删除已确认 legacy
```

如果 Codex UI 有低推理档，优先使用。

## `MEDIUM`

仅用于需要真正理解跨文件语义的任务：

```text
- 从巨大 Node 中抽 Manager
- FSM 状态所有权重构
- Tower Pipeline 迁移
- ControllerNode 逻辑拆分
- Blade ACTIVE perception/planning 从 Python 参考实现直接迁为 C++ Core
```

## 禁止默认使用更高推理

当前项目绝大多数重构不需要“无限探索”。

---

# 4. 通用 Codex Ticket 模板

每个 Ticket 开头都可以使用：

```text
Read AGENTS.md first.

Execute ONLY Ticket <ID>.

Do not inspect the entire repository unless a directly referenced dependency requires it.
Do not enter another ticket automatically.

Allowed files:
<...>

Forbidden:
<...>

Build/test budget:
<...>

Acceptance:
<...>

When acceptance is met, report:
- files changed
- responsibility moved
- behavior changed YES/NO
- build/test result
- follow-ups
- commit message

Then STOP.
```

---

# 5. Ticket 00：建立 Codex 约束文件

**优先级：P0**  
**推理：LOW**  
**预计成本：极低**

## 目标

创建仓库根目录：

```text
AGENTS.md
```

内容使用本文件第 2 节。

## 允许修改

```text
AGENTS.md
```

## 禁止

```text
任何源码
任何 CMake
任何 launch
任何 config
```

## 测试

无需编译。

## STOP

文件创建完成立即停止。

---

# 6. Tower 主线

---

## Ticket A1：收尾当前 Tower 重构，停止性能钻研

**优先级：P0**  
**推理：MEDIUM**  
**成本：中**

### 目标

检查当前 Phase 1 diff，将修改区分：

```text
A. 架构迁移
B. 性能/逐帧对齐优化
```

保留 A，非必要的 B 恢复。

### 重点检查

```text
tower_profile_estimator.cpp

尤其：
- RANSAC 并行化
- 高度分组缓存
- 为 ready 时间加入的修改
```

### 允许修改

```text
src/wtb_perception/**tower**
CMakeLists.txt
相关 tower tests
```

### 禁止

```text
wtb_control
FSM
Blade
topic 重设计
算法阈值修改
性能优化
rosbag 长时间回放
```

### Build/Test Budget

```text
最多 2 次 build
最多 1 次 tower unit tests
禁止完整 bag
```

### 验收

```text
[ ] 架构类保留
[ ] 性能追逐修改已列清
[ ] 非必要性能修改已回退
[ ] tower tests 通过
```

### STOP

输出当前 Tower 架构与 diff 摘要后立即停止。

---

## Ticket A2：确认 Tower Core 职责边界

**P0 / MEDIUM / 中**

### 目标

只检查并修正：

```text
TowerProfile
TowerProfileEstimator
TowerProfileTracker
TowerCloudFilter
TowerProfilePipeline
```

最终职责必须是：

```text
TowerProfile          = 数据
Estimator             = 单帧/批次模型估计
Tracker               = 时序模型/冻结状态
Filter                = raw + model → filtered
Pipeline              = 生命周期与调用编排
```

### 允许修改

仅上述类。

### 禁止

```text
ROS Node
控制
Blade
算法优化
```

### 测试

```text
1 build
1 tower core tests
```

### 验收

核心类中不得出现：

```text
ros::Publisher
ros::Subscriber
visualization_msgs
飞控 command
```

---

## Ticket A3：瘦身 `TowerProfileNode`

**P0 / MEDIUM / 中**

### 目标

让 Node 只负责：

```text
参数
ROS subscribe/publish
frame/time 检查
message conversion
调用 TowerProfilePipeline
debug output
```

业务状态必须进入 Pipeline/Tracker。

### 禁止

修改算法数值。

### 验收

Node 中不再实现：

```text
bootstrap 算法
稳定候选判定
模型生命周期
freeze 业务逻辑
塔筒拟合
```

---

## Ticket A4：Tower 最小单元测试补齐

**P0 / LOW / 低**

### 目标

补足以下最小测试：

```text
Estimator valid/invalid
Tracker update/freeze/reset
Filter raw→filtered
Pipeline bootstrap→ready→freeze
```

### 禁止

修改生产算法以“让测试通过”，除非确认是本轮暴露的真实 bug。

### 测试

只运行 tower tests 一次。

---

## Ticket A5：Tower 冷启动 A/B 验收

**P0 / MEDIUM / 中偏高**

> 这是 Tower 阶段唯一允许的 rosbag 对照任务。

### 目标

同一 bag：

```text
Python 从零状态启动
C++ 从零状态启动
```

比较功能级结果。

### 只比较

```text
是否成功建模
center
axis
radius/profile
freeze 所处任务阶段
filtered cloud 空间效果
reference / axis_reference / ready 契约
下游是否可继续工作
```

### 不比较

```text
ready 毫秒级时间
bootstrap_frames 完全一致
逐帧点数完全一致
bit-level 一致
```

### 禁止修改代码

本 Ticket：

```text
READ + RUN + REPORT ONLY
```

### STOP

生成：

```text
Phase1_Tower_Acceptance.md
```

然后停止。

如果存在问题，只写 Follow-up，不修。

---

# 7. ROS Interface 主线

---

## Ticket B1：业务 Topic 接口审计

**P0 / MEDIUM / 低**

### 目标

只分析当前正式业务 Topic，列出：

```text
MarkerArray 参与业务
Header.frame_id 塞业务状态
String 传复杂状态
多个 Bool 拼状态
PoseArray 语义不明确
```

### 禁止修改代码

输出：

```text
docs/interface_migration_plan.md
```

其中每一项必须有：

```text
old topic
publisher
subscriber
current msg
semantic
new msg proposal
migration priority
```

---

## Ticket B2：建立最小 `wtb_interfaces`

**P0 / LOW / 中**

### 第一批只建真正影响主链的消息

建议：

```text
MissionStatus.msg
TowerProfile.msg
HubGeometry.msg
InspectionTarget.msg
ActivePointPair.msg
SafetyStatus.msg
```

如果某个当前根本没有使用场景，不要预建。

### 禁止

替换所有 topic。

本 Ticket 只创建 package + msg + build。

---

## Ticket B3：替换 `MarkerArray → Controller`

**P0 / MEDIUM / 中**

### 目标

把控制逻辑使用的 MarkerArray 改成正式：

```text
ActivePointPair
```

### 保持

```text
MarkerArray 仍可作为 debug 输出
```

### 禁止

改 Blade 控制算法。

### 验收

```text
Controller 不再从 visualization_msgs 推导正式控制 target。
```

---

## Ticket B4：替换 FSM `Header.frame_id` 状态编码

**P1 / LOW / 中**

### 目标

正式 Mission 状态改用：

```text
MissionStatus.msg
```

### 兼容

允许短期 compatibility publisher。

### 禁止

改状态机转移逻辑。

---

## Ticket B5：接口迁移最小回归

**P0 / LOW / 低**

只验证：

```text
消息可编译
publisher/subscriber 对接
正式控制数据不依赖 Marker
Mission 状态可读取
```

禁止跑完整任务 bag。

---

# 8. `wtb_control` 主线

---

## Ticket C1：ControllerNode 职责地图

**P0 / MEDIUM / 低**

### READ ONLY

分析：

```text
ControllerNode
tower_controller.cpp
blade_controller.cpp
```

输出：

```text
docs/control_responsibility_map.md
```

每个成员/方法归类：

```text
ROS Adapter
ControlManager
TowerController
HubController
BladeController
CommandLimiter
VehicleInterface
Debug
```

禁止修改源码。

---

## Ticket C2：建立 `ControlReference` / Control Input 类型

**P0 / LOW / 低**

新增纯数据结构，例如：

```text
ControlReference
TowerControlInput
HubControlInput
BladeControlInput
```

只建类型，不迁算法。

---

## Ticket C3：抽 `CommandLimiter`

**P0 / LOW / 中**

### 迁移

集中：

```text
velocity clamp
yaw-rate clamp
NaN protection
slew/rate limiting
```

### 禁止

改 limiter 参数。

### 验收

旧 ControllerNode 调用新的 `CommandLimiter`，数值行为保持。

---

## Ticket C4：把 `TowerController` 变成独立类

**P0 / MEDIUM / 中**

当前如果仍是：

```cpp
ControllerNode::towerXXX()
```

改成：

```cpp
TowerController::compute(...)
```

### Controller 输出

只返回：

```text
ControlReference
```

不得 publish。

---

## Ticket C5：把 `HubController` 变成独立类

**P0 / MEDIUM / 中**

同 C4。

只迁逻辑，不改控制律。

---

## Ticket C6：把 `BladeController` 变成独立类

**P0 / MEDIUM / 中**

同 C4。

明确旧两个 blade control Python：

```text
REFERENCE_ONLY
```

禁止重新翻译。

---

## Ticket C7：建立 `ControlManager / Arbiter`

**P0 / MEDIUM / 中**

负责：

```text
根据 Mission/current mode
选择 Tower / Hub / Blade reference
hold/fallback
```

不得实现 PID/几何算法。

---

## Ticket C8：瘦身 `ControllerNode`

**P0 / MEDIUM / 中**

最终 Node 只保留：

```text
ROS subscriber
ROS publisher
timer
参数
message conversion
调用 ControlManager
```

### 验收

不存在大量阶段控制算法直接写在 Node callback/timer 中。

---

## Ticket C9：Control Core 单元测试

**P0 / LOW / 中**

至少：

```text
CommandLimiter
TowerController
HubController
BladeController
ControlManager mode selection
```

禁止 bag。

---

## Ticket C10：旧 Control 功能对照表

**P1 / LOW / 低**

READ ONLY。

对：

```text
tower_profile_velocity_climb.py
blade_bbox_inspection_flight_controller.py
blade_flight_point_px4_controller.py
```

列：

```text
旧职责
→
当前 wtb_control 实现位置
```

状态：

```text
COVERED
MISSING
OBSOLETE
```

只报告 MISSING，不实现。

---

# 9. Mission / 状态所有权

---

## Ticket D1：状态所有权审计

**P0 / MEDIUM / 低**

READ ONLY。

列出：

```text
MissionFsm
FermatRefinementFsm
Controller mode
未来 Blade execution state
```

对于每个状态回答：

```text
谁拥有？
谁只观察？
谁有权转移？
谁有权 reset？
```

输出：

```text
docs/state_ownership.md
```

---

## Ticket D2：MissionFsm 去除不必要的子模块细节

**P1 / MEDIUM / 中**

仅在 D1 明确发现重复所有权时执行。

目标：

Mission 只掌握：

```text
INIT
WAIT_READY
TOWER_CLIMB
HUB_PROCESS
BLADE_INSPECTION
FINISHED
ERROR
```

不要急着把 package 移到 `wtb_mission`。

先完成逻辑边界。

---

# 10. Blade 主线（2026-08-26：C++ 迁移修订版）

---

## 10.0 本阶段架构决策

Blade 后续不再采用：

```text
Python 大脚本
→ Python Core 重构
→ 再翻译 C++
```

改为：

```text
ACTIVE Python 行为
        │
        ├── 作为 reference / characterization oracle
        ▼
C++ Core
        │
        ▼
薄 ROS Node
```

目的：避免同一算法迁移两次，节省 Codex 额度。

### 最终生产目标

```text
/wtb/cloud_without_tower
        │
        ▼
BladeBBoxTracker C++          [wtb_perception]
        │
        ├── BladeGeometry C++
        └── accumulated blade cloud
        │
        ▼
BladePathPlanner C++          [wtb_planning]
        │
        ▼
InspectionPathArray / 正式路径契约
        │
        ▼
BladeExecutor（仅在 E9 确认确实缺失时迁 C++）
        │
        ▼
ActivePointPair
        │
        ▼
wtb_control::ControlManager
        │
        ▼
wtb_control::BladeController
        │
        ▼
CommandLimiter
```

### Python 定位

迁移期间：

```text
blade_bbox_inspection_planner.py       = REFERENCE / ROS compatibility
blade_bbox_tracker.py                  = REFERENCE IMPLEMENTATION
blade_control_flight_point_generator.py= ACTIVE Snake 的迁移参考 + legacy 容器
blade_bbox_inspection_flight_controller.py
                                      = execution 行为参考，不得重新实现飞行控制律
```

C++ A/B 通过后，相应 Python 生产入口改为：

```text
REFERENCE_ONLY
```

### Legacy 规则

E1 已确认的 `LEGACY_UNUSED`：

```text
BladeControlFlightPointGenerator legacy class
_smooth_controls
_polyline_samples
_transition_local_path
不可达/历史 transition 分支
_planner_enable_callback
```

后续统一：

```text
不迁移
不重构
不优化
不补算法测试
不为其设计 C++ API
```

只在最终回归通过后由 `I4 Legacy 清退` 物理删除。

---

## 已完成：E1 Blade 大脚本职责审计

**状态：DONE**

已确认最小业务 Core：

```text
BladeGeometry
BladeBBoxTracker
BladePathPlanner
```

不单拆：

```text
BladeObservationAccumulator
BladeTransitionPlanner
```

原因：累积状态属于 BBox 生命周期；活动 transition 与主路径端点、缓存和活动索引强耦合。

当前 ACTIVE 规划权威实现：

```text
BladeSnakePathGenerator
```

当前 `/inspection_paths` 仅为可视化中心线，不是正式执行路径。

---

## 已完成：E2 Python `BladeGeometry` 契约覆盖

**状态：DONE**

现有 Python `BladeGeometry` 保留为跨语言语义参考。

冻结映射：

```text
BladeBBox.e_long      → u_span
BladeBBox.e_width     → u_chord
BladeBBox.e_thickness → u_normal
```

要求：

```text
不归一化
不翻转
不修正轴
不重排边界
frame/time 语义保持
物理边界与 flight 边界严格分开
```

---

## 已完成：E3 Python `BladeBBoxTracker` 最小抽取

**状态：DONE / MIGRATION REFERENCE**

当前 `blade_bbox_tracker.py` 已集中 ACTIVE 几何状态：

```text
初始云累计
体素降采样
累计叶片点
BBox 初始化/更新
continuous frontier
s_max 平滑
root / local axis
黄色 observation correction
freeze / finish
blade switch reset
```

从现在起：

```text
不要继续美化 Python Tracker
不要继续拆 Python helper
不要做 Python 性能优化
```

它的用途是让后续 C++ 迁移不再面对整个 ROS 大脚本。

---

## Ticket E4-CXX：建立 C++ `BladeGeometry` + ROS Converter

**P0 / LOW / 低**

### 目标

在 `wtb_perception` 中建立纯 C++：

```text
BladeGeometry
```

以及：

```text
fans_move::BladeBBox
        ⇅
wtb_perception::BladeGeometry
```

### 数据源

以当前 Python `BladeGeometry` 和现有双向转换为语义金标准，不重新设计字段。

至少保持：

```text
blade_id
frame_id
stamp
origin
u_span
u_chord
u_normal
physical bounds
flight bounds
valid
stable
frozen
status
两个现有业务时间戳
```

### C++ 约束

优先：

```text
Eigen::Vector3d
纯时间值类型 (sec,nsec)
```

`BladeGeometry` Core 不依赖：

```text
NodeHandle
Publisher/Subscriber
Marker
PointCloud2
fans_move message
```

ROS message 只存在 converter 边界。

### 禁止

```text
迁 BladeBBoxTracker
修改 Python runtime
修改轴符号/边界
新建 ROS msg
新建 package
```

### 验收

```text
BladeBBox → C++ BladeGeometry → BladeBBox 无损语义 round-trip
Python/C++ 字段语义一致
```

### 测试预算

```text
最多 2 build
1 次 focused C++ test
0 bag
```

---

## Ticket E5-CXX：迁移 `BladeBBoxTracker` Core

**P0 / MEDIUM / 高**

> Blade 感知阶段最大的代码 Ticket。

### Reference

只以：

```text
wtb_perception/blade_bbox_tracker.py
+
现有 ACTIVE 节点行为
```

作为迁移参考。

不要重新从 2000+ 行 ROS 脚本中发散设计。

### C++ 目标

```text
wtb_perception/
├── include/wtb_perception/blade/blade_bbox_tracker.hpp
└── src/blade/blade_bbox_tracker.cpp
```

### 迁移 ACTIVE Core

```text
初始化多帧累计
voxel/downsample
累计可见叶片点
root seed/window
adaptive root start
initial bbox
span orientation
continuous frontier
s_max update/smoothing
cross bounds
bbox incremental update
current geometry
yellow observation correction
freeze/stable/status
finish
blade switch/reset
flight-bound lock
```

### 正式输出

```text
BladeGeometry C++
+
numeric accumulated blade cloud
```

### 严禁

```text
迁 ROS publisher/subscriber
迁 Marker
迁 Snake/path
迁 legacy
顺手优化 NumPy→C++ 数学
改变阈值
改变更新顺序
改变 axis sign
```

### Characterization

优先使用固定数值 fixture：

```text
same input
   ├── Python reference
   └── C++ tracker
          ↓
compare
origin / axes / bounds / status / freeze / finish / yellow correction
```

不要求逐行实现一致，只要求行为语义和数值容差一致。

### 测试预算

```text
最多 2 build
1 次 focused test
0 full bag
```

---

## Ticket E6-CXX：建立 C++ Blade BBox ROS Node + 短 A/B + 切生产入口

**P0 / MEDIUM / 中高**

### 目标

建立薄 Node：

```text
ROS input
   ↓
BladeBBoxTracker C++
   ↓
BladeGeometry C++
   ↓
现有 ROS contract
```

保持：

```text
/blade_bbox/state
/blade_points
现有 Marker/debug topic
现有 FSM/upstream topic
```

message/type/topic 不改。

### Node 只负责

```text
ROS callback
message conversion
frame/time gate
调用 Tracker
BladeBBox converter
PointCloud2 输出
Marker/debug
```

### A/B

只做短窗口或固定输入，对比：

```text
Python reference
vs
C++ node
```

重点：

```text
initialization
origin
axes
physical bounds
flight bounds
status/freeze/finish
/blade_points 空间语义
```

不要追求：

```text
逐帧毫秒时间完全一致
bit-level 一致
点顺序完全一致（若集合语义不要求）
```

### 通过后

正式 launch/config 切到 C++ Node，并把：

```text
blade_bbox_inspection_planner.py
blade_bbox_tracker.py
```

标记为：

```text
REFERENCE_ONLY
```

但暂不删除。

---

## Ticket E7-CXX：建立 C++ `BladePathPlanner`

**P0 / MEDIUM / 高**

> 只迁 E1 确认的 ACTIVE Snake，不救任何 legacy。

### Package

如果当前没有合适 Planning package，可在本 Ticket 创建：

```text
wtb_planning
```

但必须同时放入真实 `BladePathPlanner` Core；禁止只创建空 package 占位。

### 输入

```text
BladeGeometry
accumulated blade cloud
path request
active point/index feedback
transition start/context
```

### 输出

保持当前执行语义所需的数据：

```text
InspectionPath / InspectionPathArray 等现有正式路径结构
```

在接口迁移前不要为了“纯 C++”新造消息。

### 只迁 ACTIVE

```text
黄/红/紫/蓝主 Snake path
_requested_transition_local_path
二次 Bezier 相邻换面
return_to_hub_front 活动逻辑
clearance
surface observation point
flight point offset/validation
tip probe
executed-prefix locking
rolling path cache
```

### 明确不迁

```text
BladeControlFlightPointGenerator legacy class
_smooth_controls
_polyline_samples
_transition_local_path
已提前 return 的旧椭圆换面分支
其他 E1 标记 LEGACY_UNUSED
```

### 禁止

```text
修改路径顺序
修改四色语义
修改首尾方向
修改 transition 连续性
修改净空参数
修改 tip probe 参数
控制 PX4
```

### Characterization

固定 `BladeGeometry + blade cloud + request`，比较 Python ACTIVE Snake 与 C++：

```text
path count
path id
point ordering
flight_point
observation_point
progress_s
transition endpoint
prefix lock
```

---

## Ticket E8-CXX：BladePathPlanner ROS Node + 短 A/B + 切生产入口

**P0 / MEDIUM / 中高**

### 目标

把：

```text
blade_control_flight_point_generator.py
```

的 ROS Adapter 职责换成 C++ Node。

目标链：

```text
BladeBBox / BladeGeometry ROS input
/blade_points
path request
active index feedback
        ↓
BladePathPlanner C++
        ↓
/blade_inspection/paths InspectionPathArray
```

保持当前下游 contract。

### 通过后

```text
blade_control_flight_point_generator.py
```

整体标记：

```text
REFERENCE_ONLY
```

旧 `generation_mode=legacy` 不再进入正式运行链。

暂不物理删除，等 `I4`。

---

## Ticket E9：Blade Execution 边界确认；必要时迁 C++

**P0 / MEDIUM / 低 → 中高（只有确认缺失时）**

### 第一阶段：READ ONLY

检查：

```text
blade_bbox_inspection_flight_controller.py
wtb_control
Mission/ControlManager
```

只回答：当前 Python 脚本剩余的职责中，哪些是：

```text
PATH_EXECUTION
ROS_ADAPTER
LEGACY_CONTROL
DEBUG
```

重点确认：

```text
path point index
segment progress
pause/resume
arrival advance
path request
blade completion
ActivePointPair publish
```

### 判断

如果这些 execution 状态已经由新 Mission/Control 覆盖：

```text
DO NOT CREATE BladeExecutor
```

如果仍缺失，则开启一个独立后续 Ticket：

```text
E9b-CXX BladeExecutor
```

只迁：

```text
path execution / point advance / segment state / ActivePointPair
```

绝对不迁：

```text
位置闭环
yaw 控制
速度控制
PX4 控制律
```

这些已经属于 `wtb_control::BladeController`。

---

## Ticket E10：Blade C++ 模块级回归

**P0 / MEDIUM / 中偏高**

> Blade 阶段唯一建议的完整模块级长回归。

### 正式链

```text
cloud
→ BladeBBoxTracker C++
→ BladeGeometry
→ BladePathPlanner C++
→ execution boundary
→ ActivePointPair
→ wtb_control
```

### 验证

```text
bbox 初始化与增长
axis/sign
flight bounds
黄色 correction
freeze/finish
四色 path 顺序
transition continuity
tip probe
active target
Control 接口
```

### 规则

```text
RUN + REPORT ONLY
```

发现 bug：

```text
一个 bug = 一个独立 Follow-up Ticket
```

不要在回归对话里无限修改。

### 回归通过后

Blade Python ACTIVE 实现统一进入：

```text
REFERENCE_ONLY
```

物理删除仍由 `I4` 完成。

---

# 11. Perception Node 瘦身

---

## Ticket F1：Fermat Node 职责审计

**P1 / MEDIUM / 低**

READ ONLY。

判断哪些属于：

```text
ROS
Coordinator
Fermat FSM
Algorithm
Visualization
```

---

## Ticket F2：抽 `HubRefinementCoordinator`

**P1 / MEDIUM / 中高**

只有 F1 确认 Node 中存在大量业务协调才执行。

目标：

```text
FermatHubRefinementNode
        ↓
HubRefinementCoordinator
        ├── FermatRefinementFsm
        └── FermatHubRefinement
```

禁止重写 Fermat 算法。

---

## Ticket F3：FrontGeometry Node 瘦身

**P2 / LOW~MEDIUM / 中**

仅当 Node 明显还含业务算法时执行。

---

# 12. Safety 与 Bringup

这些任务在核心重构基本完成以后再做。

---

## Ticket G1：最小 `SafetyStatus`

**P1 / LOW / 低**

先建立统一状态消息，不建庞大 Safety package。

---

## Ticket G2：最小 `SafetyMonitor`

**P1 / MEDIUM / 中**

第一版只监测：

```text
odom timeout
cloud timeout
target invalid
controller stale
mode mismatch
```

输出：

```text
OK
DEGRADED
HOLD_REQUIRED
ABORT_REQUIRED
```

不得直接发布飞控 command。

---

## Ticket H1：建立 `wtb_bringup`

**P1 / LOW / 中**

只负责：

```text
统一 launch
统一 config include
```

最终提供：

```text
inspection_sim.launch
inspection_real.launch
```

---

## Ticket H2：Config 去重

**P2 / LOW / 中**

只处理已经确认重复的参数。

禁止顺手改参数值。

---

# 13. 最终验收

---

## Ticket I1：系统完整构建

**P0 / LOW / 低**

执行：

```text
clean build / 当前工程标准 build
```

只修本次重构造成的 build 问题。

---

## Ticket I2：完整系统仿真回归

**P0 / MEDIUM / 高**

> 整个重构周期只在这里跑一次完整系统回归。

流程：

```text
Tower
→ Stop
→ Hub
→ Blade
→ Finish
```

记录：

```text
state timeline
perception result
control result
fault
```

本 Ticket 不修改代码。

---

## Ticket I3：回归问题修复

**P0 / MEDIUM / 视问题而定**

I2 如果发现问题：

```text
一个 bug = 一个独立新 Ticket
```

禁止让 Codex 在 I2 对话里边测试边无限修。

---

## Ticket I4：Legacy 清退

**P1 / LOW / 低**

只删除满足：

```text
新模块覆盖
build 通过
回归通过
launch 不引用
Git 有历史
```

的旧代码。

---

## Ticket I5：Architecture V1 Freeze

**P1 / LOW / 低**

更新：

```text
架构图
主要 topic
状态图
active/legacy 清单
```

标记：

```text
Architecture V1 Frozen
```

---

# 14. 本周推荐执行队列（按 2026-08-26 实际进度修订）

当前已完成/基本完成：

```text
Tower A 系列          DONE / FROZEN
Interfaces B Core     DONE
Control C1-C5 Core    DONE（ControlManager focused test 的最终绿灯需人工闭环）
Blade E1              DONE
Blade E2              DONE
Blade E3 Python ref   DONE
```

不要重新执行旧 Ticket。

### 当前推荐队列

```text
人工：补绿 ControlManager focused test

E4-CXX  BladeGeometry C++ contract
E5-CXX  BladeBBoxTracker C++
E6-CXX  BBox ROS Node + 短 A/B + 切入口

E7-CXX  BladePathPlanner C++
E8-CXX  Planner ROS Node + 短 A/B + 切入口

E9      Blade execution READ ONLY
E9b     仅在 E9 确认缺失时执行

E10     Blade C++ module regression

I1      system build
I2      full system regression
```

### 可以延后

```text
B5
C10
D2
F1-F3
G1-G2
H1-H2
I4-I5
VehicleInterface 深拆
watchdog 统一出口
Dashboard 美化
```

### 核心原则

```text
不要再投资 Python Core 的美化。
Python ACTIVE 实现只作为 C++ 迁移参考和 A/B oracle。
```

---

# 15. 额度节省原则

## 15.1 全周期最多安排 3 类长时间运行

建议只有：

```text
A5   Tower A/B（已完成）
E10  Blade C++ module regression
I2   Full system regression
```

其他 Ticket：

```text
禁止主动跑长 rosbag
```

---

## 15.2 每个代码 Ticket 默认预算

```text
读取：
只读明确相关文件

修改：
一轮主体修改

Build：
最多 2 次

Test：
最多 1 次相关测试

Bag：
0 次

Profiling：
0 次
```

---

## 15.3 发现非当前问题

统一写：

```text
FOLLOW-UP:
<问题>
<文件>
<为什么不阻塞当前 Ticket>
```

然后继续当前主线。

---

# 16. Codex 强制停止协议

可以在所有 Ticket 最后加：

```text
IMPORTANT STOP CONDITION:

Once the acceptance criteria are satisfied:
1. Do not inspect unrelated files.
2. Do not optimize performance.
3. Do not improve adjacent modules.
4. Do not start the next roadmap item.
5. Do not run additional rosbag experiments.
6. Give the completion report and STOP.
```

---

# 17. 人工审查策略

Codex 每完成 3~5 个 Ticket，不要继续盲跑。

建议人工检查：

```text
git log
git diff <baseline>..HEAD
目录变化
类职责
新依赖
测试
```

重点问：

```text
有没有重新出现巨大类？
有没有新增循环依赖？
有没有算法偷偷承担 ROS？
有没有 control 权限泄漏？
有没有为了修测试改算法？
```

发现方向偏差时立即纠偏，不等一个 Phase 全做完。

---

# 18. 什么情况下应立即停止使用 Codex 继续当前任务

出现以下任一情况：

```text
- 为了一个小数值差开始修改核心算法
- 连续运行 2 次以上长 rosbag
- 开始研究“顺便发现”的性能问题
- 当前 Ticket 已完成却继续扫描其他目录
- 新建大量 utils/helpers
- 一个重构任务开始同时改 FSM + Control + Perception
- 试图重新迁移已经在 wtb_control 中的旧 control
```

立即中止对话。

把当前 diff 交给人工/ChatGPT 审查，再发新的精确 Ticket。

---

# 19. 核心架构完成的判定线（C++ Blade 版）

在额度紧张情况下，不追求“所有文件完美”。

只要满足：

```text
[ ] Tower Python 主链退出
[ ] Tower Core / Node C++ 分层成立

[ ] visualization 不再作为正式控制输入
[ ] Mission 正式状态接口存在

[ ] ControllerNode 不再承担全部控制算法
[ ] Tower / Hub / Blade Controller 独立
[ ] ControlManager 独立负责 authority / selection
[ ] CommandLimiter 独立
[ ] 唯一 command publisher 保持

[ ] BladeGeometry 正式 C++ Core 存在
[ ] BladeBBoxTracker 正式生产 Core 为 C++
[ ] Python BladeBBoxTracker 仅作 REFERENCE_ONLY

[ ] BladePathPlanner 正式生产 Core 为 C++
[ ] ACTIVE Snake 已迁 C++，LEGACY_UNUSED 未被迁移
[ ] Python flight point generator 不再是正式生产 planner

[ ] Blade execution 状态有唯一 owner
[ ] 若需要 BladeExecutor，则只负责执行，不重复 wtb_control 控制律

[ ] 固定 build 通过
[ ] Tower A/B 通过
[ ] Blade C++ module regression 通过
[ ] 完整系统仿真通过
```

即可宣布：

```text
核心架构重构完成
```

剩余：

```text
Safety
VehicleInterface 深拆
watchdog 架构统一
Bringup 美化
Package 搬家
文档整理
Legacy 物理删除
```

可以后续慢慢做。

---

# 20. 当前立即执行顺序（2026-08-26）

当前不再处于 Tower Phase 1。

现在的实际位置：

```text
Tower       FROZEN
Interfaces  CORE DONE
Control     CORE DONE / 待人工测试闭环
Blade       E1-E3 DONE，准备转 C++
```

立即执行：

```text
1. 人工补绿 ControlManager focused test
   ↓
2. E4-CXX：BladeGeometry C++ contract
   ↓
3. E5-CXX：BladeBBoxTracker C++
   ↓
4. E6-CXX：BBox Node + short A/B + production switch
   ↓
5. E7-CXX：BladePathPlanner C++（ACTIVE Snake only）
   ↓
6. E8-CXX：Planner Node + short A/B + production switch
   ↓
7. E9：execution boundary READ ONLY
   ↓
8. 仅必要时 E9b-CXX BladeExecutor
   ↓
9. E10：Blade module regression
   ↓
10. I1 / I2
```

### 禁止回头做

```text
- 继续美化 blade_bbox_tracker.py
- 再拆 Python BladeObservationAccumulator
- 把 legacy planner 翻译成 C++
- 为 legacy 补新架构
- 在 Control 中继续抽 VehicleInterface，除非最终回归暴露实际 blocker
```

---

# 21. 一句话执行纪律

> **Codex 每次只完成一个定义清楚的工程动作；达到验收线立即停止。不要让 Agent 自己决定下一步。**

