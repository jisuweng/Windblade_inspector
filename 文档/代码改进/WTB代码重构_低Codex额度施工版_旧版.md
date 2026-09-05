# WTB 代码重构：低 Codex 额度施工版

> **目标**：在有限 Codex 周额度内，优先完成影响系统长期可维护性的核心重构。  
> **使用方式**：本文件不是让 Codex 一次性执行。每个 `Ticket` 必须在**新的 Codex 对话**中单独执行，完成后 Git commit，然后停止。  
> **核心原则**：Codex 只做施工，不承担项目总体架构决策。发现超出当前 Ticket 的问题，只记录到 Follow-up，不得顺手处理。

---

# 0. 本周目标与优先级

## 0.1 本周必须完成的“核心重构”

如果额度有限，优先保证下面 5 条主线完成：

```text
A. Tower Python 主链退出
B. 正式 ROS 控制接口形成
C. wtb_control 不再是逻辑巨类
D. Blade 感知 / 规划职责分开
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
- Blade perception/planning 分离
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

# 10. Blade 主线

---

## Ticket E1：Blade 大脚本职责审计

**P0 / MEDIUM / 低**

READ ONLY。

分析：

```text
blade_bbox_inspection_planner.py
blade_control_flight_point_generator.py
```

必须把每个方法归入：

```text
Blade Perception
Blade Geometry Tracking
Blade Planning
Path Transition
Visualization
ROS Adapter
Legacy
```

输出：

```text
docs/blade_migration_map.md
```

---

## Ticket E2：建立 `BladeGeometry` 数据模型

**P0 / LOW / 低**

新增纯数据：

```text
blade id
root/tip
bbox
axis/direction
valid/confidence
timestamp/generation
```

具体字段必须来自当前实际业务，不预造无用字段。

---

## Ticket E3：抽 `BladeObservationAccumulator`

**P0 / MEDIUM / 中**

迁移：

```text
点云/观察累积
```

不得规划路径。

---

## Ticket E4：抽 `BladeBBoxTracker`

**P0 / MEDIUM / 中高**

迁移：

```text
bbox 初始化
bbox 更新
root/tip 几何
yellow correction 等当前实际几何逻辑
```

输出：

```text
BladeGeometry
```

不得生成飞行 path。

---

## Ticket E5：Blade Perception Unit Tests

**P0 / LOW / 中**

覆盖：

```text
初始化
正常更新
invalid input
reset
几何稳定性
```

---

## Ticket E6：清理 `blade_control_flight_point_generator.py` legacy

**P0 / LOW / 低**

READ + DELETE/ARCHIVE ONLY。

识别当前实际使用方法。

废弃 legacy：

```text
移出 ACTIVE 主链
```

禁止迁译废弃算法到 C++。

---

## Ticket E7：抽 `BladePathPlanner`

**P0 / MEDIUM / 中高**

输入：

```text
BladeGeometry
```

输出：

```text
BladePath
```

迁移当前真正使用的：

```text
Snake / inspection path
```

不得控制 PX4。

---

## Ticket E8：抽 `BladeTransitionPlanner`

**P1 / MEDIUM / 中**

只有当前 transition 逻辑足够独立时才拆。

如果只占少量代码：

```text
留在 BladePathPlanner
```

不要为了目录好看强拆。

---

## Ticket E9：确认是否需要 `BladeExecutor`

**P0 / MEDIUM / 低**

READ ONLY。

检查当前新 `wtb_control` 和 Mission 是否已经覆盖：

```text
path point index
segment progress
pause/resume
blade completion
```

如果已经覆盖：

```text
DO NOT CREATE BladeExecutor
```

如果没有：

输出一个最小设计，不实现。

---

## Ticket E10：Blade 接口接线

**P0 / MEDIUM / 中**

把：

```text
BladeGeometry
→ BladePathPlanner
→ BladePath / ActivePointPair
→ wtb_control
```

主链接通。

禁止算法优化。

---

## Ticket E11：Blade 模块级回归

**P0 / MEDIUM / 中偏高**

> Blade 阶段唯一建议的模块 bag 回归。

只跑一次固定数据。

验证：

```text
bbox
path
active targets
control 接口
```

只报告，不修改代码。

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

# 14. 本周推荐执行队列

为了在剩余额度内最大概率完成核心重构，不建议严格按所有 Ticket 顺序全部做。

推荐：

```text
00

A1
A2
A3
A4
A5

B1
B2
B3
B4

C1
C2
C3
C4
C5
C6
C7
C8
C9

D1

E1
E2
E3
E4
E5
E6
E7
E9
E10
E11

I1
I2
```

到这里如果全部完成：

```text
核心重构已经基本完成。
```

下面可以延后：

```text
B5
C10
D2
E8
F1-F3
G1-G2
H1-H2
I4-I5
```

---

# 15. 额度节省原则

## 15.1 全周期最多安排 3 类长时间运行

建议只有：

```text
A5  Tower A/B
E11 Blade module regression
I2  Full system regression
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

# 19. 核心架构完成的判定线

在额度紧张情况下，不追求“所有文件完美”。

只要满足：

```text
[ ] Tower Python 主链退出
[ ] Tower Core / Node 分层成立

[ ] visualization 不再作为正式控制输入
[ ] Mission 正式状态接口存在

[ ] ControllerNode 不再承担全部控制算法
[ ] Tower / Hub / Blade Controller 独立
[ ] 唯一 command publisher 保持

[ ] Blade Geometry 与 Blade Planning 分离
[ ] 废弃 Blade generator legacy 不再迁移

[ ] 固定 build 通过
[ ] Tower A/B 通过
[ ] Blade module regression 通过
[ ] 完整系统仿真通过
```

即可宣布：

```text
核心架构重构完成
```

剩余：

```text
Safety
Bringup 美化
Package 搬家
文档整理
Legacy 物理删除
```

可以后续慢慢做。

---

# 20. 当前立即执行顺序

你现在正在 Tower Phase 1 中间，因此不要从 Ticket 00 重新折腾。

建议立即：

```text
当前 Codex 对话
    ↓
发送纠偏指令
    ↓
完成 A1
    ↓
STOP

新 Codex 对话
    ↓
A2

新对话
    ↓
A3

A4

A5
```

Tower 完成以后再进入 B/C/E。

---

# 21. 一句话执行纪律

> **Codex 每次只完成一个定义清楚的工程动作；达到验收线立即停止。不要让 Agent 自己决定下一步。**

