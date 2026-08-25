# wtb_control

该包把任务状态与运动闭环拆成两个 ROS C++ node：

- `inspection_mission_fsm_node`：唯一维护 `/wtb/climb/fsm_state`、当前 blade ID 和 `/wtb/climb/fsm_epoch`，不发布运动控制量。
- `controller_node`：塔筒、轮毂和叶片三类参考速度共用一个控制循环，唯一发布 `/xtdrone/iris_0/cmd_vel_enu`。

控制器在每次 epoch 切换时先进入 `PREPARE_HOLD`，随后才接受当前 epoch 的参考；里程计、塔筒参考、轮毂目标或叶片活动点超时后立即发布零速度。线速度、加速度、坐标旋转、yaw-rate 和 PX4 门禁在唯一出口统一处理。

交互终端默认显示实时刷新表格；无终端或输出被重定向时自动保留逐行 ROS 日志。可将 `controller_node/status_dashboard` 设为 `false` 关闭表格。

```bash
source devel/setup.bash
roslaunch wtb_control controller.launch
```

运行新节点时不要同时启动 `tower_profile_velocity_climb.py`、`blade_flight_point_px4_controller.py` 或其他 `/xtdrone/iris_0/cmd_vel_enu` 发布器。原 Python 文件保留为旧链路与对照实现。

主要代码按功能拆分：`controller_node.cpp` 保留 ROS 接口和控制流程；`controller_config.hpp` 管理参数；`controller_utils.hpp` 管理状态与几何校验；`controller_types.hpp` 保存控制数据类型；`pid.hpp` 和 `terminal_dashboard.hpp` 分别负责 PID 与终端表格。
