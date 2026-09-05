# WTB 无人机自主巡检系统：架构调理与代码重构主线

> **用途**：本文件作为后续人工开发与 Codex 重构的共同总纲。  
> **原则**：任何代码整理、模块拆分、接口调整、旧脚本迁移，都必须先判断是否符合本文件中的主线；若某次修改与主线冲突，应优先更新主线并说明原因，而不是静默改变架构。  
> **当前阶段目标**：不是追求“文件更短”，而是把已有可运行科研代码逐步整理为职责明确、依赖单向、接口稳定、可测试、可替换、可真机部署的 ROS 工程系统。

---

## 0. 当前基线与重要修正

### 0.1 当前已形成的主要 ROS 包

当前 `src` 中已经形成三个核心包：

```text
wtb_pointcloud_mapping
wtb_perception
wtb_control
```

整体方向是正确的，已经从“大量独立 Python 脚本串联”进入：

```text
ROS Node
   ↓
Core / Algorithm
   ↓
FSM / Manager / Controller
```

的工程化阶段。

### 0.2 已经完成迁移、不得重复建设的控制职责

以下旧脚本中的**控制职责已经融入 `wtb_control`**：

```text
tower_profile_velocity_climb.py

blade_bbox_inspection_flight_controller.py
blade_flight_point_px4_controller.py
```

后续规则：

- 不再为它们单独建立新的 C++ Controller。
- 不再按照旧 Python 文件名逐文件“翻译”成 C++。
- 旧脚本仅作为：
  - 行为参考；
  - 参数参考；
  - 回归测试参考；
  - 遗漏功能核对参考。
- 若发现旧脚本存在新 `wtb_control` 尚未覆盖的行为，应把**功能**补进当前控制架构，而不是重新恢复旧模块。
- `/cmd_vel_enu` 等飞控主控制输出必须继续保持**唯一发布权**。

### 0.3 当前仍需重点处理的旧代码

目前主要未完成迁移/重构的内容是：

```text
automatic_tower_profile_filter.py
blade_bbox_inspection_planner.py
blade_control_flight_point_generator.py
```

以及已经迁移但仍需要进一步整理的：

```text
wtb_control::ControllerNode
wtb_control::MissionFsm / inspection_mission_fsm_node
wtb_perception 中偏重的 ROS Node
ROS topic / message 接口
launch / bringup / config
系统级测试
```

---

# 1. 最终目标：系统应该长成什么样

最终不要以“旧脚本一一对应新文件”为目标。

目标架构建议为：

```text
                         ┌─────────────────────┐
                         │   Sensors / FCU     │
                         │ LiDAR / Odom / DJI  │
                         └──────────┬──────────┘
                                    │
                                    ▼
                    ┌───────────────────────────┐
                    │ wtb_pointcloud_mapping    │
                    │ 点云转换 / 地图 / 占据数据 │
                    └──────────────┬────────────┘
                                   │
                                   ▼
                    ┌───────────────────────────┐
                    │      wtb_perception       │
                    │                           │
                    │ Tower / Front / Hub       │
                    │ Rest Angle / Blade Geo    │
                    └──────────────┬────────────┘
                                   │ typed data
                                   ▼
                    ┌───────────────────────────┐
                    │       wtb_planning        │
                    │                           │
                    │ Blade inspection path     │
                    │ transition / sampling     │
                    └──────────────┬────────────┘
                                   │
                                   ▼
                    ┌───────────────────────────┐
                    │        wtb_mission        │
                    │                           │
                    │ Mission FSM / Manager     │
                    │ Hub coordinator           │
                    │ Blade executor            │
                    └──────────────┬────────────┘
                                   │ reference
                                   ▼
                    ┌───────────────────────────┐
                    │        wtb_control        │
                    │                           │
                    │ ControlManager            │
                    │ Tower / Hub / Blade Ctrl  │
                    │ CommandLimiter            │
                    │ VehicleInterface          │
                    └──────────────┬────────────┘
                                   │
                                   ▼
                              DJI / PX4
```

同时再补两个支撑层：

```text
wtb_interfaces
    └── 系统自定义 msg / srv / action（按实际需要）

wtb_bringup
    ├── simulation launch
    ├── real launch
    └── system config
```

> 注意：这是**最终方向**，不是要求立刻创建所有包。  
> 重构过程中应优先减少风险，不为“架构漂亮”一次性制造大量新包。

---

# 2. 整个系统必须长期坚持的九条架构原则

## 原则 1：先冻结行为，再重构结构

任何“纯重构阶段”：

```text
不得同时改变：
- 算法公式
- 判断阈值
- 状态转移逻辑
- 坐标系定义
- 控制律
- Topic 实际语义
```

如果必须同时改算法，应明确标记为：

```text
功能修改
```

不能伪装成：

```text
代码清理
```

---

## 原则 2：先逻辑拆分，再物理拆文件

不要因为某文件超过 500 / 1000 行就直接拆。

必须先回答：

```text
这段代码属于：
Node Adapter？
FSM？
Manager？
Algorithm？
Data？
Control？
Visualization？
Debug / Evaluation？
```

确定职责后才能移动。

目标不是：

```text
1 个 2000 行文件
↓
10 个 200 行文件
```

而是：

```text
明确职责
+
单向依赖
+
稳定接口
```

---

## 原则 3：ROS 只负责模块边界，不负责内部算法流水线

适合使用 ROS topic 的场景：

```text
传感器 → 系统
独立进程 → 独立进程
系统 → 控制器
系统 → RViz / Debug
真正需要异步解耦的模块
```

同一进程内部：

```text
TowerEstimator
TowerFilter
FermatAlgorithm
BladeGeometryTracker
```

优先：

```cpp
直接函数调用
shared object / const reference
```

不要人为制造：

```text
/topic_a
/topic_b
/topic_c
/topic_done
```

式内部流水线。

---

## 原则 4：算法不得直接控制飞机

例如：

```text
StopClimbDetector
```

只能输出：

```text
StopClimbResult
```

不能：

```cpp
publish cmd_vel;
```

同理：

```text
BladePathPlanner
```

只能输出路径，不能切换 Offboard。

最终控制权必须收束到：

```text
wtb_control
```

---

## 原则 5：状态所有权必须唯一

一个状态只能有一个“权威拥有者”。

建议：

| 层级 | 唯一状态所有者 |
|---|---|
| 整体任务阶段 | MissionFsm |
| Hub 细分过程 | HubRefinementCoordinator / HubFsm |
| Blade 路径执行 | BladeExecutor |
| 控制模式 | ControlManager |
| 感知算法内部收敛/跟踪状态 | 各自算法对象 |

禁止：

```text
MissionFsm
Controller
Fermat Node
```

同时各自维护“实际上是同一件事”的状态副本。

---

## 原则 6：保持 raw / filtered 两路点云语义

两路点云不是重复数据，必须继续保留：

```text
Raw Cloud
   │
   ├──────────────► Tower Model
   │
   ▼
Tower Filter
   │
   ▼
Filtered Cloud
   │
   ├──────────────► Front / Hub
   └──────────────► Blade / abnormal geometry
```

其语义固定：

```text
raw:
传感器真实观测

filtered:
在当前塔筒模型假设下，剔除已解释塔筒结构后的观测
```

禁止为了“简化 topic”把二者合并。

---

## 原则 7：控制主出口必须唯一

任何时候都必须保证：

```text
Tower Controller
Hub Controller
Blade Controller
Safety
```

不直接争抢飞控 topic。

理想结构：

```text
TowerController ───┐
HubController   ───┼──► ControlManager / Arbiter
BladeController ───┘              │
                                  ▼
                           CommandLimiter
                                  │
                                  ▼
                            VehicleInterface
                                  │
                                  ▼
                               PX4 / DJI
```

---

## 原则 8：Visualization 永远不能成为业务输入

以下消息可以用于 RViz：

```text
Marker
MarkerArray
Path
debug PointCloud2
```

但正式控制逻辑不能依赖：

```text
MarkerArray → Controller
```

必须改为真正的数据消息：

```text
ActivePointPair
InspectionTarget
BladePath
HubGeometry
```

Visualization 只能是正式数据的“旁路显示”。

---

## 原则 9：Manager 不等于“新的大杂烩”

学习 EGO-Planner 的 Manager 思路，但禁止把所有东西重新塞进一个：

```text
InspectionManager.cpp 4000 行
```

Manager 应负责：

```text
组织调用
生命周期
上下游编排
结果组合
```

不应该：

```text
实现 RANSAC
实现 DBSCAN
实现 PID
实现 ROS callback
```

---

# 3. 当前代码的功能身份表

后续 Codex 每次动代码前都应先参考本表。

| 当前模块/脚本 | 当前身份 | 后续处理 |
|---|---|---|
| `wtb_pointcloud_mapping` | 已工程化 Mapping | 保持，补测试/文档一致性 |
| `front_geometry_*` | 已迁移感知算法 | 保持，瘦身 Node |
| `fermat_hub_refinement.*` | 已迁移 Hub 算法 | Core 保持，Node 后续减重 |
| `blade_rest_angle_*` | 已迁移感知算法 | 保持 |
| `MissionFsm` | 已形成任务状态机核心 | 保持，未来从 control 中独立 |
| `ControllerNode` | 当前统一控制节点 | 保留唯一控制权，但继续内部逻辑拆分 |
| `tower_controller.cpp` | 已融入控制包 | 不重新迁移 |
| `blade_controller.cpp` | 已融入控制包 | 不重新迁移 |
| `tower_profile_velocity_climb.py` | 旧控制参考 | 行为核对后退休 |
| 两个旧 blade control 脚本 | 旧控制参考 | 行为核对后退休 |
| `automatic_tower_profile_filter.py` | 仍在主链上的 Tower 感知核心 | 下一阶段重点迁移 |
| `blade_bbox_inspection_planner.py` | 混合了 Blade 感知 + 规划 | 后续拆成两个层 |
| `blade_control_flight_point_generator.py` | Blade 路径生成，含 legacy | 删除/归档 legacy 后迁移主方法 |

---

# 4. 总体施工顺序

后续原则上按照下面顺序推进：

```text
Phase 0  建立重构基线
    ↓
Phase 1  完成 Tower 感知迁移
    ↓
Phase 2  整理系统正式数据接口
    ↓
Phase 3  调理 wtb_control 内部逻辑
    ↓
Phase 4  明确 Mission / Hub / Blade 状态所有权
    ↓
Phase 5  拆 Blade：Perception → Planning
    ↓
Phase 6  瘦身 Perception ROS Nodes
    ↓
Phase 7  建立统一 Safety 机制
    ↓
Phase 8  建立 wtb_bringup 与统一配置
    ↓
Phase 9  建立完整系统回归测试
    ↓
Phase 10 清退旧代码并冻结第一版架构
```

---

# 5. Phase 0：建立“不能被重构破坏”的基线

当前非 Git 基线已落实在：

```text
代码改进/Phase0非Git重构基线.md
```

该文件固定了主成功/异常 bag、仿真场景、参数校验和、功能清单、关键数值、测试命令和证据边界。已记录的 Mapping 单测、部分 Topic 录制及 full-pipeline landing 缺口不得被解释为已有验证。

## 目标

在继续大规模整理前，先把当前能运行的行为固定下来。

## 必做

### 5.1 Git 基线

建立明确 Tag / Commit，例如：

```text
pre_architecture_cleanup_20260825
```

记录：

```text
当前 src
当前 scripts
当前 launch
当前 config
当前测试参数
```

### 5.2 建立功能清单

至少记录：

```text
Mapping 是否正常
Tower 模型是否建立
Tower 剔除是否正常
Front stop 是否正常
Fermat 是否收敛
Rest angle 是否正常
Mission 状态是否正常切换
Tower control 是否正常
Hub control 是否正常
Blade control 是否正常
```

### 5.3 建立固定测试数据

优先准备：

```text
固定 rosbag
固定 Gazebo 场景
固定参数 YAML
固定目标位置
```

### 5.4 建立基准输出

记录：

```text
Tower：
axis
center
radius
freeze 时间

Front：
stop 判定时间
stop 高度/位置

Hub：
coarse center
Fermat center
normal
target

Blade：
rest angle
bbox
path

Control：
速度峰值
yaw
目标跟踪误差

Mission：
完整状态序列
```

## 验收条件

- 能从同一 bag 重复得到可接受的结果。
- 重构前后能做数值/事件对比。
- 后续每一阶段都能回退。

---

# 6. Phase 1：完成 Tower 感知与点云剔除迁移

> **注意：这里迁移的是 `automatic_tower_profile_filter.py` 的感知/模型/剔除逻辑。**  
> 不是重新迁移已经进入 `wtb_control` 的 tower control。

## 目标

把当前依赖 Python 的：

```text
automatic_tower_profile_filter.py
```

迁移成可测试的 Core + ROS Node。

## 推荐结构

```text
wtb_perception/
├── include/wtb_perception/tower/
│   ├── tower_profile.hpp
│   ├── tower_profile_estimator.hpp
│   ├── tower_profile_tracker.hpp
│   └── tower_cloud_filter.hpp
│
├── src/tower/
│   ├── tower_profile_estimator.cpp
│   ├── tower_profile_tracker.cpp
│   └── tower_cloud_filter.cpp
│
└── src/nodes/
    └── tower_profile_node.cpp
```

## 各部分职责

### `TowerProfile`

纯数据：

```text
axis point
axis direction
radius/profile
confidence
valid
frozen
generation
timestamp
```

### `TowerProfileEstimator`

纯算法：

```text
根据 raw cloud
估计：
center
axis
radius/profile
```

禁止：

```text
ROS subscriber
ROS publisher
Marker
控制输出
```

### `TowerProfileTracker`

负责：

```text
时序更新
冻结条件
恢复/失效
历史模型
confidence
```

### `TowerCloudFilter`

只做：

```text
raw cloud
+
TowerProfile
↓
filtered cloud
```

### `TowerProfileNode`

只做：

```text
ROS input
转换
调用 Core
ROS output
debug
```

## 必须保持的兼容接口

重构初期优先保持：

```text
原 raw cloud 输入
原 /wtb/cloud_without_tower
原 tower reference
```

使下游不需要同时跟着改。

## 禁止事项

- 不修改塔筒拟合算法原理。
- 不重新设计 stop climb。
- 不改变 control。
- 不顺手统一所有 frame。
- 不重命名几十个 topic。

## 验收

同一输入下，新旧两套输出至少比较：

```text
center error
axis angle error
radius error
filtered point count
freeze time
下游 stop 结果
```

达标后：

```text
automatic_tower_profile_filter.py
```

进入 legacy/reference。

---

# 7. Phase 2：正式整理 ROS 数据接口

这是系统从“能跑”到“工程化”的关键阶段。

## 目标

逐步消除：

```text
std_msgs/String 传复杂状态
std_msgs/Header 借 frame_id 塞状态
MarkerArray 参与控制
PoseArray 传语义不明确的几何关系
大量 Bool 组合成隐式状态
```

## 建议建立

```text
wtb_interfaces/
└── msg/
```

第一批只创建真正需要的，不求多。

建议优先：

```text
MissionStatus.msg
TowerProfile.msg
HubGeometry.msg
InspectionTarget.msg
BladeGeometry.msg
BladePath.msg
ActivePointPair.msg
SafetyStatus.msg
```

## 消息设计原则

消息必须回答：

```text
这是什么？
属于哪个 epoch / mission？
坐标系是什么？
是否 valid？
置信度是什么？
时间戳是什么？
```

不要依赖订阅方“猜”。

## 优先清理顺序

### P0：必须改

```text
MarkerArray → Controller
```

替换为正式控制数据结构。

### P1：建议尽快改

```text
Header.frame_id 用作 FSM 状态
String 表达复杂任务状态
```

### P2：可逐步改

```text
多个 Bool topic
无 ID 的 PoseArray
```

## 兼容策略

允许短期：

```text
新 message
   │
   ├── 新系统使用
   └── compatibility publisher → 旧 topic
```

但 Compatibility Adapter 必须标记删除条件。

禁止让兼容层永久成为新系统的一部分。

---

# 8. Phase 3：调理 `wtb_control`，但不重做控制算法

当前 `ControllerNode` 已经成功统一了控制出口，这是必须保留的。

下一步不是重新迁移旧 control，而是：

> 把当前巨大 `ControllerNode` 的内部职责真正拆成对象。

## 目标结构

```text
ControllerNode
      │
      ▼
ControlManager
      │
 ┌────┼───────────────┐
 ▼    ▼               ▼
TowerController   HubController   BladeController
      │                 │
      └──────┬──────────┘
             ▼
       CommandArbiter
             │
             ▼
       CommandLimiter
             │
             ▼
      VehicleInterface
```

## `ControllerNode`

只负责：

```text
ROS subscribe
ROS publish
timer
parameter loading
message conversion
```

## `TowerController`

只负责：

```text
Tower 阶段参考量 → ControlReference
```

## `HubController`

只负责：

```text
Hub target / normal / alignment → ControlReference
```

## `BladeController`

只负责：

```text
ActivePointPair / blade target → ControlReference
```

## `ControlManager`

负责：

```text
当前哪个 Controller 有控制权
当前 Mission mode
选择输出
hold / fallback
```

## `CommandLimiter`

统一负责：

```text
速度上限
加速度变化率
yaw rate
异常 NaN
最大 command
```

不要在三个 Controller 分别做一套 clipping。

## `VehicleInterface`

负责：

```text
PX4 / DJI 接口适配
Offboard
arm
控制消息格式
```

以后换平台时尽量只改这里。

## 本阶段禁止

- 重新实现旧 `tower_profile_velocity_climb.py`。
- 重新实现旧 `blade_flight_point_px4_controller.py`。
- 改 PID 参数。
- 改控制律。
- 同时改 Mission FSM。

## 验收

重构前后比较：

```text
同输入 → 输出 velocity/yaw
模式切换
hold 行为
watchdog
offboard gate
command rate
```

---

# 9. Phase 4：重新明确状态层级和所有权

当前已有：

```text
MissionFsm
FermatRefinementFsm
Controller 内部 mode/state
```

以后 Blade 还会出现 Path Executor 状态。

必须提前划界。

## Mission FSM 只负责大的任务阶段

建议：

```text
INIT
WAIT_READY
TOWER_CLIMB
HUB_PROCESS
BLADE_INSPECTION
RETURN / FINISHED
ERROR
```

Mission FSM 不关心：

```text
Fermat 搜索到第几圈
Blade 当前执行黄→红过渡的第几个点
PID 是否进入某个内部状态
```

## Hub 内部过程

交给：

```text
HubRefinementCoordinator
```

内部可以拥有：

```text
WAIT_COARSE
SEARCH
WAIT_TARGET
CONVERGED
FAILED
```

向 Mission 只暴露：

```text
RUNNING
SUCCESS
FAILED
```

## Blade 内部过程

未来交给：

```text
BladeExecutor
```

内部管理：

```text
blade id
segment
point index
pause
resume
transition
complete
```

Mission 只知道：

```text
当前第几片
RUNNING
COMPLETE
FAILED
```

## Control

只知道：

```text
当前允许哪种控制模式
```

不拥有任务业务状态。

---

# 10. Phase 5：Blade 拆分——这是后面最大的重构

目前不要把：

```text
blade_bbox_inspection_planner.py
```

理解成“一个 Planner”。

它至少包含：

```text
Blade 感知/几何跟踪
+
Blade 轨迹规划
+
ROS
+
Visualization
```

## 第一刀：感知与规划分开

目标：

```text
Blade cloud / geometry observations
          │
          ▼
   BladeBBoxTracker
          │
          ▼
    BladeGeometry
          │
          ▼
 BladePathPlanner
          │
          ▼
     BladePath
```

---

## 10.1 Blade Perception

建议进入：

```text
wtb_perception/blade/
```

包括：

```text
BladeGeometry
BladeBBoxTracker
BladeObservationAccumulator
BladeGeometryCorrector
```

职责：

```text
点云累积
bbox 建立/更新
叶根/叶尖几何
几何修正
有效性判断
```

不得生成飞行控制指令。

---

## 10.2 Blade Planning

建议后续建立：

```text
wtb_planning
```

包括：

```text
BladePathGenerator
BladeTransitionPlanner
ClearanceChecker
```

输入：

```text
BladeGeometry
inspection parameters
```

输出：

```text
BladePath
```

---

## 10.3 `blade_control_flight_point_generator.py`

先做一次历史代码审查：

```text
legacy generation
snake generation
```

已经不使用的 legacy：

```text
直接归档/删除主线
```

不要为了“完整迁移”浪费时间把废弃算法翻译成 C++。

当前实际使用的 Snake 路径：

```text
迁入 wtb_planning
```

---

## 10.4 不再新建旧 Blade Controller

按当前基线：

```text
两个 blade control 旧脚本
```

已经被 `wtb_control` 吸收。

所以 Blade 这轮只重点迁：

```text
Perception
Planning
```

若旧控制脚本中仍有“路径执行状态机”功能没有进入新系统，应把这一职责定义为：

```text
BladeExecutor
```

而不是重建 FlightController。

---

# 11. Phase 6：瘦身 `wtb_perception` 的 ROS Node

现在 Core 拆得比 Node 好。

尤其：

```text
fermat_hub_refinement_node.cpp
front_geometry_node.cpp
```

仍承担较多协调逻辑。

## 判断标准

理想 Node 只应包含：

```text
subscriber
publisher
timer
tf
parameter
ROS↔Core conversion
```

一旦 Node 中出现大量：

```text
业务状态
算法步骤
target generation
复杂缓存策略
epoch 管理
状态转移
```

应考虑下沉到：

```text
Manager / Coordinator
```

## Fermat 推荐

```text
FermatHubRefinementNode
        │
        ▼
HubRefinementCoordinator
        │
        ├── FermatRefinementFsm
        └── FermatHubRefinement
```

Core 算法不需要再为了“行数”继续细拆，除非职责真的分裂。

---

# 12. Phase 7：建立统一 Safety 主线

现阶段安全逻辑可能分散在：

```text
Controller watchdog
Mission fault
perception timeout
target validity
```

最终要形成统一安全观念。

第一版不一定建立独立 ROS package，可先建立：

```text
SafetyMonitor
```

输入：

```text
odom freshness
cloud freshness
perception freshness
target validity
controller health
FCU state
mode
command
```

输出：

```text
SafetyStatus
```

等级建议：

```text
OK
DEGRADED
HOLD_REQUIRED
ABORT_REQUIRED
```

然后由 Mission / Control 统一采取策略。

禁止：

```text
感知节点突然直接发 0 速度
某个算法自己切换 OFFBOARD
```

---

# 13. Phase 8：建立统一 `wtb_bringup`

最终部署不能依赖开发者记住启动顺序。

目标：

```text
wtb_bringup/
├── launch/
│   ├── inspection_sim.launch
│   ├── inspection_real.launch
│   ├── perception.launch
│   ├── control.launch
│   └── debug.launch
│
└── config/
    ├── common/
    ├── simulation/
    └── m350/
```

最终希望：

```bash
roslaunch wtb_bringup inspection_sim.launch
```

或者：

```bash
roslaunch wtb_bringup inspection_real.launch
```

即可启动系统。

## 配置原则

参数按模块 namespace 管理：

```yaml
tower:
  ...

front_geometry:
  ...

fermat:
  ...

blade:
  ...

mission:
  ...

control:
  ...

safety:
  ...
```

不要建立一个 500 行无层次 `params.yaml`。

---

# 14. Phase 9：测试体系必须从 Unit 升到 System Regression

## Level 1：算法单元测试

必须覆盖：

```text
TowerProfileEstimator
TowerCloudFilter
FrontGeometryDetector
FermatHubRefinement
BladeRestAngleEstimator
BladeBBoxTracker
BladePathPlanner
Control math
```

---

## Level 2：状态机测试

覆盖：

```text
MissionFsm
HubFsm
BladeExecutor
ControlManager
```

重点：

```text
正常路径
timeout
invalid input
reset
重复消息
乱序消息
epoch 改变
```

---

## Level 3：模块级 bag 回归

例如：

```text
tower bag
hub bag
blade bag
```

自动输出指标。

---

## Level 4：系统仿真回归

完整：

```text
起飞
→ Tower climb
→ stop
→ Hub refinement
→ Blade inspection
→ finish
```

记录：

```text
FSM state timeline
trajectory / command
感知结果
执行时间
fault
```

---

# 15. Phase 10：旧代码清退规则

旧代码不能因为“新版本编译了”就删除。

只有同时满足：

```text
[ ] 新模块功能覆盖确认
[ ] 固定 bag 回归通过
[ ] 仿真通过
[ ] 下游 topic 已切换
[ ] README 已更新
[ ] launch 不再引用
[ ] 无其他代码 import/include
[ ] 至少保留 Git 历史
```

才删除主线旧代码。

## 旧 control 特别规则

因为已经融入 `wtb_control`：

```text
tower_profile_velocity_climb.py
两个 blade control 脚本
```

它们现在进入：

```text
REFERENCE-ONLY
```

状态。

后续只做一次：

```text
功能对照表
```

确认：

```text
旧行为 → 新 wtb_control 对应实现
```

全部覆盖后即可从运行目录清退。

不要再对这些旧脚本做“架构优化”。

---

# 16. 推荐的最终目录

```text
src/
│
├── wtb_interfaces/
│   └── msg/
│
├── wtb_pointcloud_mapping/
│   ├── include/
│   ├── src/
│   ├── test/
│   └── config/
│
├── wtb_perception/
│   ├── include/wtb_perception/
│   │   ├── tower/
│   │   ├── front_geometry/
│   │   ├── hub/
│   │   └── blade/
│   │
│   ├── src/
│   │   ├── tower/
│   │   ├── front_geometry/
│   │   ├── hub/
│   │   ├── blade/
│   │   └── nodes/
│   └── test/
│
├── wtb_planning/
│   ├── include/wtb_planning/
│   ├── src/
│   └── test/
│
├── wtb_mission/
│   ├── include/
│   ├── src/
│   └── test/
│
├── wtb_control/
│   ├── include/wtb_control/
│   │   ├── control_manager.hpp
│   │   ├── tower_controller.hpp
│   │   ├── hub_controller.hpp
│   │   ├── blade_controller.hpp
│   │   ├── command_limiter.hpp
│   │   └── vehicle_interface.hpp
│   │
│   ├── src/
│   └── test/
│
└── wtb_bringup/
    ├── launch/
    └── config/
```

### 不必马上创建的包

`wtb_mission` 和 `wtb_planning` 可以在对应模块真正迁移时再创建。

不要为了目录看起来整齐先建一堆空包。

---

# 17. 系统标准数据链

## 17.1 Tower → Hub

```text
Livox Raw Cloud
       │
       ├────────────► TowerProfileEstimator
       │                    │
       │                    ▼
       │               TowerProfile
       │                    │
       ▼                    ▼
TowerCloudFilter ◄──────────┘
       │
       ▼
Filtered Cloud
       │
       ├────────────► FrontGeometry
       │
       └────────────► Hub Refinement
```

---

## 17.2 Hub → Blade

```text
Filtered Cloud
      │
      ▼
Coarse Front Geometry
      │
      ▼
Fermat Refinement
      │
      ▼
HubGeometry
  ├── center
  ├── plane
  └── normal
      │
      ▼
Blade Rest Angle
      │
      ▼
Blade Geometry
```

---

## 17.3 Blade

```text
Blade observations
       │
       ▼
BladeBBoxTracker
       │
       ▼
BladeGeometry
       │
       ▼
BladePathPlanner
       │
       ▼
BladePath
       │
       ▼
BladeExecutor
       │
       ▼
ActivePointPair
       │
       ▼
BladeController
```

---

## 17.4 Control

```text
Mission mode
       │
       ▼
ControlManager
       │
       ├── TowerController
       ├── HubController
       └── BladeController
                │
                ▼
          ControlReference
                │
                ▼
           CommandLimiter
                │
                ▼
         VehicleInterface
                │
                ▼
             PX4 / DJI
```

---

# 18. Codex 每次工作必须遵守的流程

每次给 Codex 一个阶段任务时，必须要求它按照下面流程。

## Step 1：先分析，不修改

Codex 必须先输出：

```text
当前相关文件
当前调用链
输入
输出
状态
ROS topic
参数
依赖
测试
```

不能一上来就批量改代码。

---

## Step 2：建立“迁移映射表”

必须说明：

```text
旧代码中的每一项职责
       ↓
新架构放在哪里
```

例如：

| 旧职责 | 新位置 |
|---|---|
| tower fit | TowerProfileEstimator |
| freeze logic | TowerProfileTracker |
| cloud mask | TowerCloudFilter |
| marker | TowerProfileNode / Visualization |
| velocity control | 已在 wtb_control，不迁 |

出现无法归类的职责时先标记，不要随便塞进 utils。

---

## Step 3：明确本轮“不改什么”

例如：

```text
本轮不改：
- 算法阈值
- topic
- frame
- FSM
- control
```

这是避免 Codex 越修越大的关键。

---

## Step 4：最小闭环修改

一次只完成一个可验证目标。

例如：

```text
先抽 TowerProfileEstimator
编译
测试
Commit

再抽 TowerCloudFilter
编译
测试
Commit
```

不要：

```text
一次同时重构 Tower + Control + Topic + Launch
```

---

## Step 5：编译

至少：

```bash
catkin_make --pkg <package>
```

或当前工程约定的构建方式。

---

## Step 6：测试

必须运行现有：

```text
gtest
bag evaluator
```

如果没有测试，应为核心算法补最小测试。

---

## Step 7：报告变化

Codex 每轮结束必须说明：

```text
修改了哪些文件
迁移了哪些职责
删了什么
新增了什么
是否改变运行行为
测试结果
仍有哪些 legacy
下一步建议
```

---

## Step 8：Git checkpoint

每个阶段应独立 Commit。

Commit 语义例如：

```text
refactor(tower): extract tower profile estimator
refactor(control): split command limiter from controller node
feat(interfaces): add typed hub geometry message
test(tower): add bag regression evaluator
```

---

# 19. Codex 禁止事项

后续可以直接把本节作为 Codex 的长期约束。

## 禁止 1

禁止看到大文件就机械拆成：

```text
xxx_utils
xxx_helpers
xxx_common2
xxx_manager_final
```

必须按职责拆。

## 禁止 2

禁止在“重构”任务中主动改变算法行为。

## 禁止 3

禁止重新实现已经进入 `wtb_control` 的旧 Tower/Blade Controller。

## 禁止 4

禁止出现第二个正式飞控 command publisher。

## 禁止 5

禁止新增：

```text
MarkerArray → control
```

类业务依赖。

## 禁止 6

禁止为了模块化，把同进程算法步骤全部改成 ROS topic。

## 禁止 7

禁止让算法 Core 直接依赖：

```text
RViz
Marker
ROS Publisher
Service Client
```

除非该类本身就是 ROS Adapter。

## 禁止 8

禁止在 Node 内继续堆积业务状态。

## 禁止 9

禁止无验收地删除旧代码。

## 禁止 10

禁止一次跨多个阶段大范围“顺手优化”。

---

# 20. 判断一个模块是否真正拆完

以后不要以“文件行数”为判断标准。

一个模块拆完，应满足：

## 职责

```text
[ ] 一句话能描述职责
[ ] 没有明显第二职责
```

## 输入输出

```text
[ ] 输入明确
[ ] 输出明确
[ ] invalid 情况明确
```

## 状态

```text
[ ] 状态所有者唯一
[ ] reset 行为明确
```

## ROS

```text
[ ] Algorithm 不直接 publish
[ ] Node 主要负责 IO
```

## 依赖

```text
[ ] 依赖方向单向
[ ] 无循环 include/import
```

## 参数

```text
[ ] 参数按模块归属
[ ] 没有散落 magic number
```

## 测试

```text
[ ] 能独立构造输入
[ ] 能检查输出
```

全部基本满足后，才叫：

```text
逻辑拆分完成
```

而不是：

```text
.cpp 拆成了三个文件
```

---

# 21. 判断是否达到“工程落地”要求

最终工程冻结前至少检查：

## Build

```text
[ ] 干净环境可构建
[ ] package 依赖正确
[ ] 无依赖本机绝对路径
```

## Launch

```text
[ ] 仿真一键启动
[ ] 真机一键启动
[ ] 无隐藏手动启动顺序
```

## Interface

```text
[ ] 正式业务接口有明确类型
[ ] visualization 不参与控制
[ ] frame / timestamp / valid 定义明确
```

## Mission

```text
[ ] 状态所有权唯一
[ ] timeout 明确
[ ] reset 明确
[ ] ERROR / HOLD 路径明确
```

## Control

```text
[ ] 唯一 command publisher
[ ] 模式切换可追踪
[ ] 限幅集中
[ ] watchdog 存在
[ ] FCU 失联处理明确
```

## Perception

```text
[ ] stale data 可识别
[ ] confidence / valid 可表达
[ ] 算法失败不会产生危险 target
```

## Safety

```text
[ ] odom timeout
[ ] lidar timeout
[ ] perception invalid
[ ] target invalid
[ ] mode mismatch
[ ] emergency hold / abort
```

## Test

```text
[ ] unit test
[ ] FSM test
[ ] bag regression
[ ] complete simulation
```

## Documentation

```text
[ ] 架构图
[ ] topic/interface 表
[ ] state diagram
[ ] 参数说明
[ ] launch 说明
[ ] 真机部署步骤
```

---

# 22. 当前优先级

按照当前代码状态，建议严格按下面优先级。

## P0：现在马上做

```text
1. 冻结当前可运行版本
2. 建固定 bag / 仿真回归
3. 拆 automatic_tower_profile_filter
4. 建立旧 control → 新 wtb_control 功能对照表
```

## P1：Tower 完成后

```text
5. 建 wtb_interfaces
6. 消灭 MarkerArray → Controller
7. 拆 ControllerNode 内部逻辑
```

## P2

```text
8. 明确 Mission / Hub 子状态层级
9. 拆 BladeBBoxTracker
10. 建 BladePathPlanner
```

## P3

```text
11. 瘦身 perception nodes
12. SafetyMonitor
13. wtb_bringup
14. 系统完整 regression
```

## 最后

```text
15. 清退 scripts 旧主链
16. 冻结 architecture v1
```

---

# 23. 对旧 scripts 目录的最终处理原则

不要立刻删除整个 `scripts`。

阶段性可以变成：

```text
legacy/
├── reference_control/
├── reference_perception/
└── reference_planning/
```

但**运行主链不能再依赖已退休脚本**。

推荐状态标签：

```text
ACTIVE
MIGRATING
REFERENCE_ONLY
RETIRED
```

当前建议：

```text
automatic_tower_profile_filter.py     MIGRATING

blade_bbox_inspection_planner.py      ACTIVE / TO_SPLIT
blade_control_flight_point_generator  ACTIVE / TO_SPLIT

tower_profile_velocity_climb.py       REFERENCE_ONLY
旧 blade control ×2                   REFERENCE_ONLY

front_geometry_climb_stop.py          REFERENCE_ONLY
fermat_hub_optimizer.py               REFERENCE_ONLY
blade_rest_angle_estimator.py         REFERENCE_ONLY
```

当对应回归全部通过后：

```text
REFERENCE_ONLY → RETIRED
```

---

# 24. 架构冻结条件

只有满足以下条件，才建议宣布：

```text
Architecture V1 Frozen
```

至少：

```text
[ ] Tower Python 主链退出
[ ] Blade perception/planning 完成主要迁移
[ ] wtb_control 不再是一个逻辑巨类
[ ] Mission 状态所有权明确
[ ] visualization 不作为正式控制输入
[ ] typed interfaces 基本形成
[ ] 唯一 command publisher
[ ] 一键 simulation bringup
[ ] 一键 real bringup
[ ] 固定 bag regression
[ ] 完整任务仿真通过
```

冻结后，后续开发原则应转为：

```text
优先新增算法实现
保持接口
保持状态机主框架
避免再大规模搬目录
```

---

# 25. 每次重构前的人工/Codex共同检查表

开始任务前：

```text
[ ] 本轮属于哪个 Phase？
[ ] 本轮唯一目标是什么？
[ ] 哪些行为必须保持不变？
[ ] 输入/输出是什么？
[ ] 谁拥有状态？
[ ] 是否会产生新的 ROS topic？
[ ] 是否真的需要新的 ROS node？
[ ] 是否可能出现第二控制出口？
[ ] 是否会碰已经迁移完成的旧 control？
[ ] 回归方法是什么？
```

结束任务后：

```text
[ ] 编译通过
[ ] 单元测试通过
[ ] bag/仿真回归通过
[ ] README/接口说明同步
[ ] 无新增循环依赖
[ ] 无无意义 utils
[ ] 无重复控制逻辑
[ ] Legacy 状态更新
[ ] Git commit
```

---

# 26. 一句话主线

后续无论人工还是 Codex，都可以用下面这条判断修改是否正确：

> **传感器数据进入 Mapping / Perception；Perception 只解释世界；Planning 只生成怎么走；Mission 只决定现在该做什么；Control 只负责把当前任务参考量可靠地变成唯一的飞行指令；Safety 可以否决，但其他模块不能越权。**

进一步压缩：

```text
Observe
  ↓
Understand
  ↓
Plan
  ↓
Decide
  ↓
Control
  ↓
Act
```

任何代码不知道自己属于哪一层，都应该被重新审视。

---

# 27. 当前最推荐的下一步

从现状出发，下一次实际施工建议只做：

```text
automatic_tower_profile_filter.py
        ↓
TowerProfile
TowerProfileEstimator
TowerProfileTracker
TowerCloudFilter
TowerProfileNode
```

并明确：

```text
不碰 wtb_control 控制算法
不碰 Blade
不改 FSM
不改现有 stop 算法
不大规模改 topic
```

完成 Tower 回归以后，再进入：

```text
wtb_interfaces
→ ControllerNode 内部逻辑拆分
→ Blade perception/planning
```

这条顺序风险最低，也最容易持续保持“每一步都能跑”。

---

## 版本维护建议

建议在文件头部增加版本，例如：

```text
Architecture Roadmap Version: 1.0
Date: 2026-08-25
```

当后续架构发生真正变化时：

```text
1.0 → 1.1 → 1.2
```

并在 Git 中同步保存。

不要让这份总纲成为“一次写完后没人看的 README”；它应该是后续所有大规模代码修改的架构约束。
