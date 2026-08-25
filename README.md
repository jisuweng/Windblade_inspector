# WTBInspector workspace

基于 ROS/catkin 的风机叶片无人机巡检仿真工作空间。

## 版本定位

`release/3.0` 是 WTBInspector 系统 C++ 架构改造的起始版本。后续将按照既定重构主线，逐步把感知、规划、任务状态机与控制模块整理为职责明确、接口稳定且可独立测试的 C++ 工程结构；该版本表示改造开始，并不表示全部迁移已经完成。

## 常用入口

- 图形化控制面板：`python3 windblade.py`
- 仿真启动入口：`shfiles/wind/1.1.开仿真.sh`
- PX4 launch 选择器：`shfiles/PX4启动/仿真环境.sh`

## 目录说明

| 位置 | 用途 |
| --- | --- |
| `src/` | ROS 软件包源码 |
| `scripts/` | Python 节点、自动化与测试脚本 |
| `shfiles/` | 操作入口脚本；`wind/` 为日常流程，`PX4启动/` 为 PX4 辅助工具 |
| `config/`、`gazebo/` | 仿真配置与场景资源 |
| `文档/图片/仿真现象/` | 仿真现象与点云处理截图 |
| `Latex/` | 技术报告源文件与导出 PDF |
| `bags/`、`experiment_results/` | 本地产生的数据和实验结果（不纳入版本控制） |
| `build/`、`devel/`、`logs/` | catkin 构建与运行生成目录（不纳入版本控制） |

根目录保留 `windblade.py` 作为控制面板入口；本地的 `QGroundControl.AppImage` 也保留在此，便于直接启动，且已被 Git 忽略。
