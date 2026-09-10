# Phase 0 非 Git 重构基线

> 建立日期：2026-08-25  
> 范围：补齐功能清单、固定测试数据、固定仿真输入和基准输出。Git checkpoint、Tag 与远端发布不在本文范围内。  
> 证据原则：本文把“本轮重新执行”“历史 bag 复算”“源码确认”和“当前缺证据”分开记录，不把 inspection-only 结果写成完整降落成功。

## 1. 基线用途

后续纯结构重构必须先回答：

1. 是否使用了本文固定的输入、场景和参数；
2. 接口、状态序列和数值是否仍在容差内；
3. 若结果不同，属于明确批准的功能修改，还是未经批准的重构漂移；
4. 当前证据属于单元测试、bag 复算还是完整 SITL。

本文与 `docs/regression_test_plan.md` 配合使用：本文固定“当前选哪一份数据和当前结果是什么”，后者定义“以后怎样比较”。

## 2. 固定测试资产

### 2.1 主成功样本 G0-SUCCESS

| 项目 | 固定值 |
| --- | --- |
| Bag | `experiment_results/全流程实验/第2次_20260822/bags/angle_030_run_01.bag` |
| 大小 | `865388043` bytes |
| SHA-256 | `bd9e053b0f696e224c68ef2b69a3303241900b21b92ded78541c83d940404099` |
| 时长 | `979.145 s` |
| 消息数 | `2335200` |
| 用途 | Mapping、Tower、Front、Hub、Mission、三叶片 inspection-only 事件基线 |
| 成功边界 | 到达 `INSPECTION_FINISHED`、`final_blade_index=3` |
| 不证明 | `AUTO.LAND`、`landed_state=1`、disarm；也不能证明当前 C++ 控制链已经完成同等全程飞行 |

对应历史结果必须一并保留：

| 文件 | SHA-256 |
| --- | --- |
| `results/angle_030_run_01/result.json` | `e2a0bb3abe3c5cf46ea963425ace32c010e9e989fa0298a01247c57b54a12559` |
| `results/angle_030_run_01/tower_result.json` | `7e996de39c270d0045bf444c6a26d52da04cbe5278b007bd6b330c777f61d2c4` |
| `第2次_20260822/summary.csv` | `76ba837ddbdbec5c0b703d3cc1c2c4d768b5ad45f96c3946d74235722e63aa2b` |

历史 JSON 内的 `bag` 字段仍保存旧实验目录绝对路径；当前权威位置以上表实际文件为准，不因路径字符串陈旧判定 bag 损坏。

### 2.2 异常样本 G0-FAILURE

| 项目 | 固定值 |
| --- | --- |
| Bag | `experiment_results/回归数据/叶片巡检bag包/front_geometry_failure_20260818_103626.bag` |
| 大小 | `613984199` bytes |
| SHA-256 | `398de919012f1c46db15c5736a905375a4d1d4e744cada4ecd0ec1ac44f0824c` |
| 时长 | `736.556 s` |
| 消息数 | `1737709` |
| 用途 | Front geometry 边界/失败路径、Tower 连续输出、Hub 重试行为 |
| 限制 | 不是完整三叶片成功样本，不得用来证明正常终态 |

### 2.3 固定仿真场景和参数

| 资产 | SHA-256 |
| --- | --- |
| `config/auto_simulation_wind_turbine_2_inspection.yaml` | `91bf1ac4dce57f6bbcbb7f27515bb69feb706783831a3218813f2dbf0a89bd8e` |
| `gazebo/worlds/Wind_Turbine_2.world` | `632bddb914746f020693f42b81677aaabfc367fea36df0061c65daabf54cbd1a` |
| `/home/byz/PX4_Firmware/launch/Wind_Turbine_2.launch` | `f5b4495190b79179d892ce09056a8bdbae25cdde9c1bf816efb73990efbb9e69` |
| `support/fans_move_repro_20260729(1)/fans_move_repro_20260729/gazebo_models/WTB/model.sdf` | `eb00b30a86a85e3071adc980e52cfaf967a5dea02c892c0670e09998ab37d16f` |
| `scripts/automation/analyze_simulation_bag.py` | `5adf6a755570091fd34db565441587543f64a1ddf809f1840cdc84d6293b94b3` |

固定场景参数：

```text
风机：x=0, y=0, z=0, yaw=-1.183 rad
无人机：x=0, y=-12, z=0.2, yaw=1.6 rad
自动起飞高度：2.0 m
LiDAR 最大量程：30.0 m
主样本停机角：30°
实验模式：inspection_only
```

批量仿真入口固定为：

```bash
./shfiles/批量实验/运行风机巡检批量实验.sh
```

该入口会生成新实验目录，不能覆盖上述 golden bag。

## 3. 固定回放规则

### 3.1 通用规则

- 使用新的 ROS master，清理旧的 latched publisher；设置 `/use_sim_time=true` 并回放 `/clock`。
- 同一个 Topic 不能同时由 bag 和被测节点发布。
- 只回放被测节点的外部输入；bag 中的历史派生输出只用于 baseline 读取，不能与 candidate producer 并发。
- baseline 和 candidate 使用相同参数、frame、随机 seed 和输入 Topic。
- 可视化 Marker 不作为 pass/fail 业务输入。

### 3.2 Phase 1 Tower 单节点输入

Tower C++ Node 对照时，主 bag 只回放：

```text
/clock
/wtb/odom
/wtb/current_cloud_world
/wtb/front_geometry_stop/hub
```

主 bag 未记录 `/wtb/climb/stop_at_position`。为重现历史外部冻结，应在相对 bag 起点 `80.807 s` 注入一次 `std_msgs/Bool(data=true)`；该事件时间来自历史 stop 事件，不允许 candidate 自行改写。

对照输出：

```text
/wtb/cloud_without_tower
/wtb/removed_tower_cloud
/wtb/tower_profile/status
/wtb/tower_profile/ready
/wtb/tower_profile/reference
/wtb/tower_profile/axis_reference
/wtb/tower_profile/axis_reference_identity
```

## 4. 当前功能清单

| 功能 | 当前结论 | 证据 | 尚缺什么 |
| --- | --- | --- | --- |
| Mapping 世界点云 | 可用 | 主 bag 有 `/wtb/current_cloud_world` 8127 条；本轮包构建通过 | `wtb_pointcloud_mapping` 当前注册单测为 0 |
| Tower 模型建立 | 可用 | 主 bag `tower_profile/ready=true`；首次 ready `10.005 s` | C++ Tower ROS Node 尚未完成同 bag 对照 |
| Tower 点云剔除 | 可用 | 主 bag `/wtb/cloud_without_tower` 8126 条；冻结帧 633 点中保留 590、剔除 43 | 新旧点级/体素级比较尚未执行 |
| Front stop | 可用 | candidate `77.494 s`、confirmed `77.826 s`、stop `80.807 s` | C++ Tower 输出切换后需确认 stop 时间不漂移 |
| Fermat / Hub | 可用但属历史运行证据 | `geometry_converged=true`、ACK 匹配、alignment 完成 | 当前 C++ 全子链未做同 bag 端到端复跑 |
| Rest angle | 部分可用 | 独立停机角数据集和 C++ 离线评估存在 | 主 golden bag 未记录 `/rest_angle`，不能从该 bag 冻结数值 |
| Mission 状态 | inspection-only 可用 | 42 个去重状态，终态 `INSPECTION_FINISHED`，最终叶片 3 | 不是 full-pipeline landing 证据 |
| Tower control | 有历史基线 | 主 bag 有 3332 条 `/cmd_vel_enu` | 当前 C++ 控制链只完成单测和启动/Tower 回放，不是全程飞行证明 |
| Hub control | 有历史基线 | 主 bag 三轮 Hub 对齐并进入 Blade | 当前 C++ 版本未完成同 bag 数值对照 |
| Blade control | inspection-only 历史基线可用 | 三片叶片均完成至 `BLADE_RETURN` | 当前 recorder 缺少结构化 bbox/path/active pair/raw PX4 setpoint，不能做完整数值等价 |
| Landing | 无成功基线 | 主样本 `auto_land_seen=false`、`landed=false`、`disarmed_after_land=false` | 需要新的 full-pipeline golden run |

## 5. 主成功样本基准输出

### 5.1 Tower

```text
首次模型 ready：10.005 s
首次 TOWER_FROZEN：80.824 s
塔心（WTB map）：x=0.017702 m, y=12.006391 m
冻结高度处半径：0.664408 m
最高 confirmed 轴参考：z=62.25 m
confirmed 高度范围：0.50–62.50 m
confirmed bins：122
guidance bins：18
fit_mad：0.004 m
center condition：1.2
```

历史塔筒多 bag 汇总保存在：

```text
experiment_results/塔筒轮廓评估实验/多Bag质量评估/批量评估汇总.csv
```

其 SHA-256 为 `c02a32bcaa3b5fb588a672f480339a39db81d6533378ead9d1b751099101a57f`。

### 5.2 Front / Hub

```text
candidate time：77.494 s
confirmed time：77.826 s
stop time：80.807 s
stop height：70.250 m
5 s overshoot：1.394 m
stop 后 2–5 s |vz| 中位数：0.325 m/s

最后 front hub：(0.657810, 9.582935, 71.084198) m
最后 front normal：(0.008906, -0.988589, 0.150377)
最后 Fermat hub：(0.488132, 9.466891, 71.072119) m
rotor plane point：(0.279596, 9.331224, 71.024914) m
rotor normal：(0.011611, -0.996365, 0.084387)
```

### 5.3 Mission / Blade

完整去重状态序列以 `result.json` 的 `fsm_states` 为准，关键检查如下：

```text
geometry_converged=true
matching_ack=true
alignment_complete=true
inspection_finished=true
inspection_error=false
final_fsm_state=INSPECTION_FINISHED
final_blade_index=3
```

每片叶片必须保持：

```text
BLADE_BBOX_BUILD
→ BLADE_APPROACH
→ BLADE_YELLOW
→ BLADE_YELLOW_TO_RED
→ BLADE_RED
→ BLADE_RED_TO_PURPLE
→ BLADE_PURPLE
→ BLADE_PURPLE_TO_BLUE
→ BLADE_BLUE
→ BLADE_RETURN
```

### 5.4 历史最终速度命令

主 bag 中 `/xtdrone/iris_0/cmd_vel_enu` 共 3332 条：

```text
|vx| peak = 0.372381 m/s
|vy| peak = 0.500000 m/s
|vz| peak = 1.000000 m/s
|yaw_rate| peak = 0.521540 rad/s
三轴速度模长 peak = 1.118034 m/s
```

这些是旧运行链的行为冻结值，不是要求未来控制器追求相同峰值；纯结构迁移阶段不得无说明地超过它们。

## 6. 本轮重新执行的测试基线

执行命令：

```bash
catkin build wtb_pointcloud_mapping wtb_perception wtb_control --no-status
catkin run_tests wtb_pointcloud_mapping wtb_perception wtb_control --no-status
catkin_test_results build/wtb_pointcloud_mapping
catkin_test_results build/wtb_perception
catkin_test_results build/wtb_control
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s scripts/tests -p 'test_*.py' -v
python3 scripts/tests/test_automatic_tower_profile_filter.py
python3 scripts/tests/test_paper_fermat_geometry.py
python3 scripts/tests/test_tower_profile_target_handshake.py
```

结果：

| 检查 | 当前结果 |
| --- | --- |
| 三个 C++ 包构建 | 全部成功，无构建警告 |
| `wtb_pointcloud_mapping` | 0 tests；这是缺口，不写成“测试通过” |
| `wtb_perception` | 42 tests，0 error，0 failure |
| `wtb_control` | 24 tests，0 error，0 failure |
| Python unittest discover | 25 tests：23 passed，2 import/collection errors |
| Python tower 独立测试 | PASS |
| Paper Fermat 独立测试 | PASS |
| Tower target handshake 独立测试 | PASS |

两个 Python 收集错误均来自：

```text
test_cluster_stop_odometry_guard.py
test_cluster_stop_rotor_geometry.py
```

它们仍从根目录导入不存在的 `cluster_stop_climb.py`。这是测试入口漂移，不是本轮重构造成的算法失败；在修复前必须持续作为已知基线缺口报告。

## 7. Bag 复算结果

本轮使用当前 `analyze_simulation_bag.py` 对 G0-SUCCESS 重新只读分析，关键结果与保存的 `result.json` 一致：

```text
classification=PASS_INSPECTION
duration_s=979.145
tower_profile_ready=true
candidate_count=25
confirmed_time_s=77.826
stop_time_s=80.807
stop_height_m=70.25
geometry_converged=true
matching_ack=true
alignment_complete=true
inspection_finished=true
final_fsm_state=INSPECTION_FINISHED
final_blade_index=3
auto_land_seen=false
landed=false
disarmed_after_land=false
```

复算命令：

```bash
python3 scripts/automation/analyze_simulation_bag.py \
  experiment_results/全流程实验/第2次_20260822/bags/angle_030_run_01.bag \
  --angle 30 \
  --success-mode inspection_only
```

## 8. Phase 0 完成判定与遗留缺口

非 Git 部分已经具备：功能清单、固定 bag、固定场景、固定参数、完整性校验和、当前基准输出、测试命令和证据边界。

以下内容作为已记录缺口进入后续阶段，不阻止把“Phase 0 基线建立”标记为完成，但禁止在报告中忽略：

1. Mapping 尚无注册单元测试；
2. 主 bag 缺少 `/rest_angle`、结构化 bbox/path/active pair 和 raw PX4 setpoint；
3. 主 bag 是 inspection-only，不含 landing/disarm；
4. Python unittest 仍有两个旧导入路径错误；
5. Phase 1 C++ Tower Node 完成后，仍必须进行新旧同 bag 点级/事件级对照；
6. 在补录 full-pipeline golden run 前，不得宣称完整自动降落回归已经建立。
