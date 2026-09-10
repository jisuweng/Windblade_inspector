# 重构发现记录

本文件只记录疑似 Bug、控制风险和阻碍安全拆分的技术债，不在 Phase 1 修复。每项都需要独立复现和用户批准后才能改变运行行为。

## 已排除项

- `/livox/lidar` 与 `/livox/lidar_filtered` 并存是刻意的双点云架构。
- Mapping 当前使用 raw `/livox/lidar` 不是 Bug。
- `/wtb/occupied_cloud` 只由 `/wtb/cloud_without_tower` 更新，是当前刻意的数据隔离。
- Catkin `package.xml` 静态检查未发现构建依赖循环；Mission/Fermat 和 Mission/executor 的 Topic 反馈环是运行闭环，不等于包循环依赖。
- `INSPECTION_FINISHED` 不自动落地是当前任务/外部 runner 分工，不直接判为 Bug。

## RF-001：加速度 callback 参数名不匹配

**Location**

`scripts/仿真环境启动/multirotor_communication.py`：`construct_target(..., afx, afy, afz, ...)` 与两个 `cmd_accel_*_callback()`。

**Current Behavior**

callback 以 `ax/ay/az` 关键字调用只接受 `afx/afy/afz` 的函数。主链目前没有 acceleration producer，所以正常自动任务未触发。

**Expected Behavior**

收到合法 `cmd_accel_flu/enu` 后应构造 `motion_type=2` 的 PositionTarget，而不是 callback 异常。

**Reason it may be a bug**

Python 关键字不匹配通常直接抛 `TypeError`；接口声明和实现不一致。

**Risk**

High：一旦启用加速度控制，callback 失效；但贸然修改会激活一条从未在主链验证的控制路径。

**Suggested Fix**

在隔离测试中先锁定 type mask/frame/数值契约，再统一关键字并增加两个 callback 单测。

**Verification**

向两个 accel Topic 各发一次非零 `Twist`，验证无异常、raw PositionTarget acceleration 字段正确、mask/frame 分别正确；不得连接真实飞行器。

## RF-002：最终控制桥没有 stale command TTL

**Location**

`multirotor_communication.py` 的 `target_motion` 与 30 Hz `start()` loop。

**Current Behavior**

最后一个 position/velocity/acceleration target 被无限保存和重发；没有到达时间、owner、epoch、TTL 或 publisher-liveness 检查。

**Expected Behavior**

安全设计需要明确“命令多久有效、过期后进入哪种 HOLD、如何记录 owner 和交接”的可验证契约。

**Reason it may be a bug**

上游异常退出后，非零速度可能无限持续；ROS 连接断开本身不会清空内存目标。

**Risk**

Critical：飞行安全边界。任何修复都会改变控制行为，属于后续 Critical Safety Fix，不能顺手修改。

**Suggested Fix**

先设计 source/epoch/received-at/expiry 和 timeout-to-current-pose-HOLD，再做 SITL 故障注入与交接回归。

**Verification**

SITL 中分别杀死 velocity/position producer，测量最后输入到 fallback 的时间、PositionTarget mask、模式和轨迹；验证新 owner 接管不会被旧 epoch 覆盖。

## RF-003：bag 配置记录了错误的 PX4 fault Topic

**Location**

`config/auto_simulation.yaml` 的 `/blade_px4_controller/fault`；`blade_flight_point_px4_controller.py` 默认 `/wtb/blade_inspection/fault`。

**Current Behavior**

runner 记录前者，源码和 Mission owner 使用后者。若无外部 remap，PX4 fault 可能未被 bag 捕获。

**Expected Behavior**

回归记录应捕获 Mission 实际消费的 fault Topic，并明确 source。

**Reason it may be a bug**

当前启动配置没有看到把两个名字 remap 到一起的证据。

**Risk**

High：运行中的 fault 仍可能驱动 Mission error，但事后证据缺失，造成误判。

**Suggested Fix**

确认 live ROS graph 后，单独修改 recorder 清单或显式 remap；不要同时改生产接口。

**Verification**

注入可控 stale point fault，确认 Mission 进入 `INSPECTION_ERROR`，bag 内同一时刻存在实际 fault 消息。

## RF-004：全链 recorder 缺少关键叶片和最终控制输出

**Location**

`config/auto_simulation.yaml:record_topics`。

**Current Behavior**

未记录 `/blade_bbox/state`、`/blade_points`、`/blade_inspection/paths`、`active_point_pair`、`cmd_pose_enu` 和 `/mavros/setpoint_raw/local`。

**Expected Behavior**

至少能离线证明 bbox→path→active pair→XTDrone Pose→raw PositionTarget 的一一对应和状态时序。

**Reason it may be a bug**

现有“全程巡检”bag 即使包含最终 FSM，也无法比较这些要求输出。

**Risk**

High for refactor validation，Low for current runtime：不一定影响飞行，但使后续重构无法被证伪。

**Suggested Fix**

Phase 2 前新增一次 golden recorder 变更，评估 bag 体积后只加必需的结构化 Topic。

**Verification**

`rosbag info` 必须列出 regression plan 的 required outputs；抽样验证 message type、数量和时间覆盖完整任务。

## RF-005：planner enable 参数/callback 没有实际订阅

**Location**

`scripts/blade_bbox_inspection_planner.py` 的 `planner_enable_topic`、`_planner_enable_callback` 与构造函数 Subscriber 列表。

**Current Behavior**

参数和 callback 存在，但没有 `rospy.Subscriber(planner_enable_topic, ...)`。当前实际 enable 来自 `/wtb/climb/fsm_state`。

**Expected Behavior**

接口应二选一：明确只由 Mission FSM 门控并删除/弃用旧参数，或确实注册 enable Topic；不能从参数表误以为它有效。

**Reason it may be a bug**

配置该参数不会产生预期行为，是静默的无效配置。

**Risk**

Medium：对当前主链可能无影响；启用 subscriber 反而可能引入第二状态权威。

**Suggested Fix**

先搜索所有 launch/GUI 消费者并确认设计意图。若 Mission FSM 是唯一 authority，优先做明确 deprecation，而不是恢复第二 enable 通道。

**Verification**

契约测试证明只有 FSM 可改变 planner enabled，历史 launch 无依赖；或为保留接口建立优先级和冲突测试。

## RF-006：Fermat 失败没有强类型故障通道到 Mission owner

**Location**

`scripts/停机角估计.py` 的 `FAILED_HOLD`；`tower_profile_velocity_climb.py` 的 fault subscriber。

**Current Behavior**

Fermat session/target/search 失败后清 ready/converged/alignment 并停在 `FAILED_HOLD`，但没有发布 Mission owner 当前订阅的 `/wtb/blade_inspection/fault`。Mission Hub 状态可能只表现为持续等待。

**Expected Behavior**

失败应有可观测、可归属、带 identity/time 的任务事件；由 Mission policy 决定 error/重试/HOLD。

**Reason it may be a bug**

算法已经判定不可继续，而任务层没有明确终止/恢复事件。

**Risk**

High：可能形成长时间无进展；但增加 fault 会改变现有失败策略。

**Suggested Fix**

先用 failure bag 证明实际路径，再在 FSM 协议阶段设计强类型 fault 和 policy，不能直接复用无来源 String 后就结束任务。

**Verification**

强制 target timeout/search failure，确认当前 baseline 的状态；未来版本应在约定时间发唯一故障事件并进入批准的 Mission 状态。

## RF-007：九个业务脚本均为超大文件，职责边界混合

**Location**

根目录脚本行数约为：bbox planner 2787、path generator 2273、停机角 1685、executor 1472、Mission owner 1335、tower filter 1136、front geometry 1022、PX4 controller 962。

**Current Behavior**

算法、ROS adapter、参数加载、状态缓存、可视化/日志和错误策略常在同一文件/类中。generator 同时保留 legacy+snake；停机角在一个 wrapper 中嵌入两个程序。

**Expected Behavior**

在不改变 Topic/FSM/数值的前提下，可把 pure geometry、message adapter、runtime node 和 visualization 分离，并用 contract tests 固定边界。

**Reason it may be a bug**

不是当前功能 Bug，而是高变更耦合：小改动难以证明只影响一个职责。

**Risk**

Medium–High，因文件而异；控制/FSM 大文件高于感知纯函数。

**Suggested Fix**

按 readiness 分批，首选 `automatic_tower_profile_filter.py`；先抽纯函数/数据类，不改入口和接口。

**Verification**

同一输入的单测、bag replay、消息契约和性能基线全部通过。

## RF-008：停机角脚本以源码字符串动态 compile/exec

**Location**

`scripts/停机角估计.py` 的 `_FERMAT_HUB_OPTIMIZER_SOURCE`、`_BLADE_REST_ANGLE_ESTIMATOR_SOURCE` 和 `_load_expanded_program()`。

**Current Behavior**

两个大模块不是正常 Python module，而是在运行时编译到虚拟文件名。静态分析、IDE 跳转、coverage、import 单测、traceback 与依赖声明都更困难。

**Expected Behavior**

算法类应成为可 import 模块，wrapper 只负责 ROS node composition；公开行为保持完全相同。

**Reason it may be a bug**

不是算法 Bug，但动态装载隐藏真实包依赖与代码边界，增加重构和故障定位风险。

**Risk**

High：该脚本位于 Hub/Fermat 闭环，拆分时任何 namespace/import 差异都可能改变行为。

**Suggested Fix**

暂缓到前半链 golden replay 与 Fermat identity tests 完整后；第一步只做逐字迁移和兼容 wrapper。

**Verification**

虚拟旧实现与新 module 对同一 occupancy snapshot 的 hub/direction/target/phase 逐事件比较。

## RF-009：executor 保留未注册的服务 handler 和局部状态

**Location**

`scripts/blade_bbox_inspection_flight_controller.py` 的 start/pause/resume/stop 参数、handler、`PAUSED` 等；构造函数明确不 advertise services。

**Current Behavior**

外部无法调用这些 service，但代码仍维护相关方法和状态，容易让维护者误判存在第二个任务 authority。

**Expected Behavior**

运行接口与源码表达一致；若主 FSM 是唯一 authority，未注册 legacy 控制面应明确隔离或最终移除。

**Reason it may be a bug**

属于 dead/latent code，不是当前运行 Bug；未来误注册可能绕过 Mission owner。

**Risk**

Medium：删除可能破坏隐含单测/人工调试；恢复注册则是高风险行为变化。

**Suggested Fix**

先建立引用清单和 executor contract tests，后续只做明确的 legacy quarantine/deprecation。

**Verification**

ROS master service 列表前后相同；Mission 只能由 `/wtb/climb/fsm_state` 驱动。

## RF-010：Mission/Fault/Ready 主要依赖无 epoch 的 latched String/Bool

**Location**

`/wtb/climb/fsm_state`、`/wtb/climb/stop`、多项 `ready/converged/alignment`、String fault/status。

**Current Behavior**

新订阅者立即接收旧 latched 值；消息没有 run ID 或业务 epoch。部分节点用 state-entry time、Header identity 和本地 reset 缓解，部分 Bool/String 无法证明属于当前任务。

**Expected Behavior**

跨节点任务事件最终应能区分 producer generation、run、event time、source 和状态版本。

**Reason it may be a bug**

节点单独重启或旧 publisher 尚存时，可能把上一轮状态解释为本轮状态。

**Risk**

High for protocol refactor，Medium for controlled single-run launch。直接换消息会影响全链。

**Suggested Fix**

在后续 FSM protocol phase 设计强类型 `wtb_msgs`；保留兼容 bridge，逐 Topic 迁移。

**Verification**

节点重启、producer restart、ROS time rollback 和两轮任务连续运行测试，证明旧 epoch 不能触发新任务。

## RF-011：桥的 callback 与发布 loop 缺少显式锁/一致快照

**Location**

`multirotor_communication.py` 的 `coordinate_frame`、`motion_type`、`target_motion`、hover 和 auto state。

**Current Behavior**

rospy callback 更新多个相关字段，主循环同时读 `target_motion`；没有 lock 或不可变 command envelope。

**Expected Behavior**

一次控制更新应作为完整快照发布，frame/type/mask/value/source/time 相互一致。

**Reason it may be a bug**

整对象引用赋值虽通常原子，但构造前后还更新多个字段；自动状态与普通 callback 之间缺少显式同步契约。

**Risk**

Medium–High：难复现的交接竞态；加锁也需验证 callback latency。

**Suggested Fix**

与 TTL/ownership 一起设计不可变 command envelope 和单点锁，不单独做零散锁补丁。

**Verification**

高频交错发布六类命令并记录 raw setpoint，检查每条 mask/frame/value 组合完整，无混合帧。

## RF-012：`active_point_pair` 用 MarkerArray 承担控制协议

**Location**

executor publisher 与 `blade_flight_point_px4_controller` parser：`/blade_inspection/active_point_pair`。

**Current Behavior**

`visualization_msgs/MarkerArray` 的 namespace、ID 和 points 被当作 control/flight 点对解析；同一消息也用于 RViz。

**Expected Behavior**

控制数据应有强类型消息，明确 flight point、observation point、blade/state/path/index、identity 和有效期；Marker 仅作可视化投影。

**Reason it may be a bug**

不是当前算法 Bug，但 Marker 约定缺少编译期检查，namespace 或显示代码变化可能破坏运动控制。

**Risk**

High：直接影响 PX4 目标；迁移应最后进行并双写比对。

**Suggested Fix**

后续扩展 `wtb_msgs` 或现有 `InspectionPoint` 控制 envelope，先并行发布，PX4 端 shadow compare 后切换。

**Verification**

每帧强类型消息与旧 MarkerArray 解析结果位置/identity exact 或在 1e-9 内；故障/陈旧语义一致。

## RF-013：参数治理分散且运行 snapshot 不能直接还原全部默认

**Location**

九个节点的 CLI、private ROS params、全局 params、硬编码常量、YAML 和 runner command。

**Current Behavior**

tower filter/Mission owner 主要用 CLI；bbox/generator/executor/PX4 用私有 ROS params；front geometry 大量硬编码；stop-angle 同时用 private/global/兼容 param。runner 多数只启动默认值。

**Expected Behavior**

每次实验应能从一份版本化配置和参数 snapshot 还原所有行为参数，并标识来源/默认值。

**Reason it may be a bug**

同名参数、兼容 fallback 和源码 default 可能导致“yaml 看起来相同、实际行为不同”。

**Risk**

Medium：配置迁移本身可能改变解析优先级。

**Suggested Fix**

先生成只读参数清单和 source-of-truth map；逐节点迁移，保持 CLI/ROS/YAML 优先级兼容。

**Verification**

启动日志/rosparam dump 与契约清单逐项一致；旧命令行得到相同最终参数对象。

## RF-014：现有 full-named bag 不能证明完整叶片控制链

**Location**

`experiment_results/回归数据/全程巡检_成功_1.bag` 及当前 recorder contract。

**Current Behavior**

bag 含 tower/front/Fermat/FSM 等，但 `rosbag info` 未列出 bbox/path/active pair/cmd_pose/raw PositionTarget。

**Expected Behavior**

“full pipeline 回归证据”应覆盖 Mission 到最终控制出口，并单独验证 landing/disarm。

**Reason it may be a bug**

文件名或 FSM 终态不能替代未记录接口的行为证据。

**Risk**

Medium：主要是证据完整性，不直接说明当次飞行失败。

**Suggested Fix**

保留该历史 bag 作为前半链基线；另录 G3/G4 golden bag，不改名伪装覆盖范围。

**Verification**

新 bag 的 `rosbag info` 与 regression required outputs 清单逐项匹配。

## RF-015：文档和默认配置对 Mapping 输入的描述存在漂移

**Location**

`src/wtb_pointcloud_mapping/config/mapping.yaml` 当前 raw 输入；`src/wtb_pointcloud_mapping/README.md` 和 `mapping_config.h` 默认仍有 filtered 描述/默认。

**Current Behavior**

实际 launch 先 load YAML，所以 runtime 使用 raw；只看 README 或头文件默认可能误判。

**Expected Behavior**

文档应明确“默认代码值、当前部署 YAML、双点云设计”三者的优先级。

**Reason it may be a bug**

属于文档/配置漂移，容易诱发错误的“修复 mapping 输入”。

**Risk**

Medium：错误维护决策风险；当前 runtime 本身正确。

**Suggested Fix**

后续只更新说明和配置来源注释，不改变 raw runtime input。

**Verification**

启动后 `rosparam get /input/cloud_topic` 与 ROS graph 均为 `/livox/lidar`；README 同时说明 filtered 分支用途。

## RF-016：根目录业务节点未形成标准 Catkin Python 包

**Location**

`scripts/*.py` 与 `fans_move` 自定义消息依赖。

**Current Behavior**

runner 以绝对 workspace 路径执行脚本；算法类不具备稳定 Python package import 路径，`fans_move` 消息必须先在当前 workspace 编译并 source。

**Expected Behavior**

ROS entrypoint、可 import 算法模块、消息包依赖和安装规则应显式声明，同时保留旧脚本兼容入口。

**Reason it may be a bug**

不是当前运行 Bug，但会导致测试、安装空间、不同 cwd 和部署复制行为不一致。

**Risk**

Medium：一次性搬迁全部脚本风险很高。

**Suggested Fix**

在功能拆分阶段建立一个最小业务 Catkin Python package，先迁纯模块，旧脚本只做代理；不要同时改 Topic/FSM。

**Verification**

devel/install space、任意 cwd、旧 runner 命令和 Python 单测均可加载同一实现。

## RF-017：现有测试集合与当前源码结构不同步

**Location**

`scripts/tests/`，尤其 `test_cluster_stop_odometry_guard.py`、`test_cluster_stop_rotor_geometry.py`、`test_paper_fermat_geometry.py`。

**Current Behavior**

Phase 1 运行 `unittest discover` 共发现 26 项：23 项通过，3 项在导入/收集阶段报错。两个 cluster-stop 测试从 `scripts/cluster_stop_climb.py` 导入，但实现当前位于 `scripts/前期测试脚本/`；paper Fermat 测试期待 `停机角估计.py` 导出已不存在的 `BladeHubFrontDetector`。另外部分 `test_*.py` 使用自定义 `run()` 而非 unittest case，discover 导入成功但不计入用例：单独运行时 `test_automatic_tower_profile_filter.py` 通过，`test_tower_profile_target_handshake.py` 因 fixture 缺少当前实现的 `pending_fault` 状态而失败。

**Expected Behavior**

统一入口应能收集并运行全部声明测试，测试引用当前生产实现或明确标记为 legacy/归档。

**Reason it may be a bug**

测试已不能作为全绿基线；后续重构失败可能与既有陈旧测试混在一起。

**Risk**

High for refactor confidence，Low for current runtime：不直接改变飞行，但会削弱回归门。

**Suggested Fix**

先确认三个测试对应的是当前算法还是已归档 legacy；分别更新 import/断言或移入 legacy test suite。将自定义 `run()` 接入统一 runner，但不要为让测试通过而恢复已废弃生产接口。

**Verification**

在固定 ROS/Python 环境中，统一命令能够收集所有目标测试；无 import error，测试数量固定并在 CI/本地一致。

## 优先级汇总

| Priority | Findings | Action gate |
|---|---|---|
| P0 安全设计 | RF-002 | 必须先有 TTL/HOLD/ownership 设计和 SITL 故障回归；不是 Phase 1 修复项 |
| P1 可疑功能/证据缺口 | RF-001、RF-003、RF-004、RF-006、RF-017 | 各自复现后单独批准；先补观测与测试 |
| P1 高耦合协议 | RF-010、RF-011、RF-012 | 暂缓到 FSM/control protocol 阶段 |
| P2 低行为风险清理 | RF-005、RF-007、RF-009、RF-013、RF-015、RF-016 | 先做引用/契约测试；适合分小提交 |
| P2 高复杂度拆分 | RF-008 | 等前半链 golden replay 完成后再做 |
