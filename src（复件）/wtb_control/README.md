# wtb_control

该包把任务状态与运动闭环拆成两个 ROS C++ node：

- `inspection_mission_fsm_node`：唯一维护 `/wtb/climb/fsm_state`、当前 blade ID 和 `/wtb/climb/fsm_epoch`，不发布运动控制量。
- `controller_node`：塔筒、轮毂和叶片三类参考速度共用一个控制循环，唯一发布 `/xtdrone/iris_0/cmd_vel_enu`。

FSM 内部采用两级结构：`MissionState` 只表达 `INIT → WAIT_READY → TOWER_CLIMB → HUB_PROCESS → BLADE_INSPECTION → FINISHED/ERROR`；轮毂细节由 `HubState` 管理，桨叶执行与颜色路径分别由 `BladeState`、`BladeSegment` 管理。所有推进集中在 `MissionFsm::update()`，ROS 回调只更新输入缓存。

为兼容现有 controller、Python 模块和历史 bag，`/wtb/climb/fsm_state` 继续发布原扁平状态名。新的分层观察话题为：

- `/wtb/mission/state`
- `/wtb/mission/hub_state`
- `/wtb/mission/blade_state`
- `/wtb/mission/blade_segment`
- `/wtb/mission/fault_reason`

控制器在每次 epoch 切换时先进入 `PREPARE_HOLD`，随后才接受当前 epoch 的参考；里程计、塔筒参考、轮毂目标或叶片活动点超时后立即发布零速度。线速度、加速度、坐标旋转、yaw-rate 和 PX4 门禁在唯一出口统一处理。

交互终端默认由 controller 独占显示一张实时刷新表格，同时汇总 Mission、Hub、Blade、Segment、故障、飞行器状态和最终控制量。FSM 在表格可用时不再输出普通状态 INFO 行，避免覆盖表格；无终端或输出被重定向时自动恢复逐行 ROS 日志。可将两个节点的 `status_dashboard` 都设为 `false` 关闭表格模式。终端绘制实现在 `terminal_visualizer.hpp`。

```bash
source devel/setup.bash
roslaunch wtb_control controller.launch
```

运行新节点时不要同时启动 `tower_profile_velocity_climb.py`、`blade_flight_point_px4_controller.py` 或其他 `/xtdrone/iris_0/cmd_vel_enu` 发布器。原 Python 文件保留为旧链路与对照实现。

控制节点由三个源文件共同编译成同一个进程：`controller_node.cpp` 负责启动、任务仲裁、安全限制和唯一速度出口；`tower_controller.cpp` 负责塔筒与轮毂参考速度；`blade_controller.cpp` 负责桨叶参考速度。共享类声明在 `controller_node.hpp`，参数、通用校验、数据类型、PID 和终端表格继续放在各自头文件中。
