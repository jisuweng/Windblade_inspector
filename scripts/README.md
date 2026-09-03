# 根目录脚本职责

这里只记录 `scripts/` 根目录的运行脚本。子目录中的实验、自动化、仿真
辅助脚本不属于当前叶片巡检主链路。

Tower 生产入口现为 `wtb_perception/tower_profile_node`；`automatic_tower_profile_filter.py` 仅保留为 `REFERENCE_ONLY`。

## 当前运行链路

```text
automatic_tower_profile_filter
        -> front_geometry_climb_stop
        -> 停机角估计
        -> tower_profile_velocity_climb
        -> blade_bbox_inspection_planner
        -> blade_control_flight_point_generator (snake)
        -> blade_bbox_inspection_flight_controller
        -> blade_flight_point_px4_controller
        -> /xtdrone/iris_0/cmd_pose_enu
```

只有最后一个节点发布叶片巡检的位置控制指令。`tower_profile_velocity_climb`
只负责爬塔阶段的速度指令，并在进入叶片阶段前释放 `/cmd_vel_enu`。

## 根目录脚本

| 脚本 | 角色 | 主要输出 |
| --- | --- | --- |
| `automatic_tower_profile_filter.py` | 点云中的塔筒剔除和塔筒轮廓估计 | `/wtb/cloud_without_tower`、塔筒参考 |
| `front_geometry_climb_stop.py` | 前端几何确认和爬升停止触发 | `/wtb/climb/stop`、轮毂/法向初值 |
| `停机角估计.py` | Fermat 轮毂估计和停机角/叶片方向估计 | `/hub_center`、`/blade_direction`、`/rest_angle` |
| `tower_profile_velocity_climb.py` | 总任务 FSM、爬塔和叶片阶段协调 | `/wtb/climb/fsm_state`、`/xtdrone/iris_0/cmd_vel_enu` |
| `blade_bbox_inspection_planner.py` | 根据叶片点云建立动态观察盒；不直接控机 | `/blade_bbox/state`、`/blade_points`、RViz 盒/路径标记 |
| `blade_control_flight_point_generator.py` | 根据结构化观察盒生成 `InspectionPathArray` | `/blade_inspection/paths` |
| `blade_bbox_inspection_flight_controller.py` | 按总 FSM 执行当前路径点，并发布一个活动点对 | `/blade_inspection/active_point_pair`、阶段完成/故障 |
| `blade_flight_point_px4_controller.py` | 坐标转换、速度平滑、PX4 门禁和位置指令适配 | `/xtdrone/iris_0/cmd_pose_enu` |

## 容易混淆的地方

- `blade_bbox_inspection_planner.py` 的 `/inspection_paths` 是 RViz
  `MarkerArray` 可视化，不是飞控执行路径。
- 真正被执行器消费的路径是
  `/blade_inspection/paths`，消息类型为 `wtb_interfaces/InspectionPathArray`，
  由 `blade_control_flight_point_generator.py` 的 `snake` 模式发布。
- `blade_control_flight_point_generator.py` 仍包含旧的
  `BladeControlFlightPointGenerator` 和 `generation_mode=legacy` 分支；当前
  主链路没有使用它。后续清理时应先把这部分单独归档，再考虑改文件名。
- `blade_bbox_inspection_planner.py` 发布的是结构化 `/blade_bbox/state`；
  旧的 `/blade_bbox` Marker 只用于显示，不能拿来代替结构化包围盒。

## 启动约束

当前叶片主链路应只启动一份 planner、snake path generator、flight
controller 和 PX4 controller。不要同时启动 `generation_mode=legacy`，也不要
让其他节点发布 `/xtdrone/iris_0/cmd_pose_enu` 或 `/cmd_vel_enu`。

注意：当前 `config/auto_simulation.yaml` 只登记了塔筒剔除、前端几何、停机角
估计和爬塔四个前置程序，并不会自动启动上面的四个 blade 节点。叶片链路应由
专用 launch/启动入口统一拉起，避免手工重复启动节点。
