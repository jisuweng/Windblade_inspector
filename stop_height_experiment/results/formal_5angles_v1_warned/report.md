# 风机停升高度实验报告

## 实验解释

本报告对5个叶片角度bag分别运行每种算法的10个固定随机种子。同一bag上的10次运行共享完全相同的飞行轨迹与传感器数据，因此**只衡量算法随机性，不是10次独立飞行**；报告不据此计算传感器泛化置信区间。
方法级结果先在每个bag内汇总，再对5个bag等权宏平均，避免将50个seed结果伪装成独立样本。

- 本轮5个规范命名bag此前的独立审查结论为 **VALID_WITH_WARNINGS**；它们通过硬性有效性检查，但仍保留轨迹和上游感知预热差异等限制。
- 统一的 **5秒 burn-in** 排除了录包开头的在线方法更新，避免将初始预热直接计入停升触发；它不能消除录制前已形成的持久累计地图差异。
- 实际结果中仅60° bag出现TowerTransition停升事件，对应数据中只有060出现`TOWER_FROZEN`。因此 **TowerTransition只作为诊断基线，不能作角度间横向公平比较**。

## 矩阵校验

- manifest bag数：`5`（期望5）
- event数：`400`（期望400 = 5×8×10）
- 校验结果：**PASS**

## 方法汇总（5个bag等权宏平均）

排名按漏检/无效率、晚触发率、成功触发绝对误差中位数、运行时间P95依次比较；这是一种字典序展示，不是综合分数。误差统计只覆盖成功产生停升事件的结果，失败率单独保留。

| 排名 | 方法 | 触发率 | 带内率 | 早停率 | 晚停率 | 绝对误差中位数/m | seed高度标准差/m | 运行P95/ms |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | LateFusion | 100.0% | 0.0% | 100.0% | 0.0% | 3.610 | 0.160 | 191.766 |
| 2 | FrontGeometry | 100.0% | 0.0% | 100.0% | 0.0% | 4.182 | 0.284 | 89.772 |
| 3 | M4BlindSeed | 100.0% | 0.0% | 100.0% | 0.0% | 5.504 | 0.972 | 109.198 |
| 4 | RGBYDepth | 100.0% | 0.0% | 100.0% | 0.0% | 51.041 | 0.000 | 45.459 |
| 5 | M5Map | 92.0% | 14.0% | 78.0% | 0.0% | 4.087 | 0.962 | 23.245 |
| 6 | M1Map | 70.0% | 0.0% | 70.0% | 0.0% | 5.592 | 0.489 | 57.217 |
| 7 | TowerTransition | 20.0% | 0.0% | 20.0% | 0.0% | 4.393 | 0.000 | 0.025 |
| 8 | Cluster4 | 0.0% | 0.0% | 0.0% | 0.0% | — | — | 22.340 |

## seed=7 当前工程默认结果（非主汇总）

seed=7是当前工程默认随机种子，仅作为可复现的单次配置快照。**主结论仍使用全部10个seed的bag内统计和5-bag宏平均**，本表不参与替代或重排主汇总。

| 角度/° | Bag | 方法 | 状态 | 停升高度/m | 有符号误差/m |
|---:|---|---|---|---:|---:|
| 0.0 | stopangle_000.bag | TowerTransition | NO_TRIGGER | — | — |
| 0.0 | stopangle_000.bag | Cluster4 | NO_TRIGGER | — | — |
| 0.0 | stopangle_000.bag | FrontGeometry | EARLY_TRIGGER | 79.734 | -2.577 |
| 0.0 | stopangle_000.bag | M1Map | EARLY_TRIGGER | 76.885 | -5.426 |
| 0.0 | stopangle_000.bag | M4BlindSeed | EARLY_TRIGGER | 71.588 | -10.723 |
| 0.0 | stopangle_000.bag | M5Map | PASS_IN_BAND | 81.556 | -0.755 |
| 0.0 | stopangle_000.bag | RGBYDepth | EARLY_TRIGGER | 0.486 | -81.825 |
| 0.0 | stopangle_000.bag | LateFusion | EARLY_TRIGGER | 79.836 | -2.475 |
| 15.0 | stopangle_015.bag | TowerTransition | NO_TRIGGER | — | — |
| 15.0 | stopangle_015.bag | Cluster4 | NO_TRIGGER | — | — |
| 15.0 | stopangle_015.bag | FrontGeometry | EARLY_TRIGGER | 78.364 | -3.947 |
| 15.0 | stopangle_015.bag | M1Map | NO_TRIGGER | — | — |
| 15.0 | stopangle_015.bag | M4BlindSeed | EARLY_TRIGGER | 78.072 | -4.239 |
| 15.0 | stopangle_015.bag | M5Map | NO_TRIGGER | — | — |
| 15.0 | stopangle_015.bag | RGBYDepth | EARLY_TRIGGER | 1.034 | -81.277 |
| 15.0 | stopangle_015.bag | LateFusion | EARLY_TRIGGER | 79.737 | -2.574 |
| 30.0 | stopangle_030.bag | TowerTransition | NO_TRIGGER | — | — |
| 30.0 | stopangle_030.bag | Cluster4 | NO_TRIGGER | — | — |
| 30.0 | stopangle_030.bag | FrontGeometry | EARLY_TRIGGER | 77.409 | -4.902 |
| 30.0 | stopangle_030.bag | M1Map | EARLY_TRIGGER | 78.691 | -3.619 |
| 30.0 | stopangle_030.bag | M4BlindSeed | EARLY_TRIGGER | 77.409 | -4.902 |
| 30.0 | stopangle_030.bag | M5Map | EARLY_TRIGGER | 78.200 | -4.111 |
| 30.0 | stopangle_030.bag | RGBYDepth | EARLY_TRIGGER | 77.507 | -4.804 |
| 30.0 | stopangle_030.bag | LateFusion | EARLY_TRIGGER | 77.507 | -4.804 |
| 60.0 | stopangle_060.bag | TowerTransition | EARLY_TRIGGER | 77.917 | -4.393 |
| 60.0 | stopangle_060.bag | Cluster4 | NO_TRIGGER | — | — |
| 60.0 | stopangle_060.bag | FrontGeometry | EARLY_TRIGGER | 75.892 | -6.419 |
| 60.0 | stopangle_060.bag | M1Map | EARLY_TRIGGER | 74.773 | -7.538 |
| 60.0 | stopangle_060.bag | M4BlindSeed | EARLY_TRIGGER | 76.608 | -5.703 |
| 60.0 | stopangle_060.bag | M5Map | EARLY_TRIGGER | 76.300 | -6.011 |
| 60.0 | stopangle_060.bag | RGBYDepth | EARLY_TRIGGER | 77.323 | -4.988 |
| 60.0 | stopangle_060.bag | LateFusion | EARLY_TRIGGER | 77.421 | -4.890 |
| 90.0 | stopangle_090.bag | TowerTransition | NO_TRIGGER | — | — |
| 90.0 | stopangle_090.bag | Cluster4 | NO_TRIGGER | — | — |
| 90.0 | stopangle_090.bag | FrontGeometry | EARLY_TRIGGER | 77.960 | -4.351 |
| 90.0 | stopangle_090.bag | M1Map | EARLY_TRIGGER | 79.907 | -2.404 |
| 90.0 | stopangle_090.bag | M4BlindSeed | EARLY_TRIGGER | 77.459 | -4.852 |
| 90.0 | stopangle_090.bag | M5Map | EARLY_TRIGGER | 77.459 | -4.852 |
| 90.0 | stopangle_090.bag | RGBYDepth | EARLY_TRIGGER | -0.000 | -82.311 |
| 90.0 | stopangle_090.bag | LateFusion | EARLY_TRIGGER | 78.258 | -4.053 |

## 各角度与方法

`unique`按状态、触发时刻/位置、Hub估计及高度误差（1e-6精度）计数；运行时间不参与unique。

| 角度/° | 方法 | 触发/10 | 停升高度中位数/m | 有符号误差中位数/m | 绝对误差P90/m | seed标准差/m | unique |
|---:|---|---:|---:|---:|---:|---:|---:|
| 0.0 | TowerTransition | 0/10 | — | — | — | — | 1 |
| 0.0 | Cluster4 | 0/10 | — | — | — | — | 1 |
| 0.0 | FrontGeometry | 10/10 | 79.734 | -2.577 | 2.678 | 0.149 | 10 |
| 0.0 | M1Map | 6/10 | 74.068 | -8.243 | 8.452 | 1.381 | 7 |
| 0.0 | M4BlindSeed | 10/10 | 75.203 | -7.108 | 11.222 | 3.798 | 10 |
| 0.0 | M5Map | 10/10 | 80.999 | -1.312 | 8.192 | 3.249 | 10 |
| 0.0 | RGBYDepth | 10/10 | 0.486 | -81.825 | 81.825 | 0.000 | 1 |
| 0.0 | LateFusion | 10/10 | 79.937 | -2.374 | 2.475 | 0.091 | 10 |
| 15.0 | TowerTransition | 0/10 | — | — | — | — | 1 |
| 15.0 | Cluster4 | 0/10 | — | — | — | — | 1 |
| 15.0 | FrontGeometry | 10/10 | 79.293 | -3.018 | 4.067 | 0.765 | 10 |
| 15.0 | M1Map | 5/10 | 76.148 | -6.163 | 6.163 | 0.318 | 6 |
| 15.0 | M4BlindSeed | 10/10 | 78.072 | -4.239 | 4.633 | 0.576 | 10 |
| 15.0 | M5Map | 8/10 | 77.524 | -4.787 | 4.973 | 0.154 | 9 |
| 15.0 | RGBYDepth | 10/10 | 1.034 | -81.277 | 81.277 | 0.000 | 1 |
| 15.0 | LateFusion | 10/10 | 79.737 | -2.574 | 2.584 | 0.150 | 10 |
| 30.0 | TowerTransition | 0/10 | — | — | — | — | 1 |
| 30.0 | Cluster4 | 0/10 | — | — | — | — | 1 |
| 30.0 | FrontGeometry | 10/10 | 77.507 | -4.804 | 4.902 | 0.094 | 10 |
| 30.0 | M1Map | 10/10 | 78.543 | -3.768 | 3.827 | 0.490 | 10 |
| 30.0 | M4BlindSeed | 10/10 | 77.507 | -4.804 | 4.902 | 0.178 | 10 |
| 30.0 | M5Map | 10/10 | 78.249 | -4.062 | 4.121 | 0.164 | 10 |
| 30.0 | RGBYDepth | 10/10 | 77.507 | -4.804 | 4.804 | 0.000 | 1 |
| 30.0 | LateFusion | 10/10 | 78.200 | -4.111 | 4.804 | 0.349 | 10 |
| 60.0 | TowerTransition | 10/10 | 77.917 | -4.393 | 4.393 | 0.000 | 1 |
| 60.0 | Cluster4 | 0/10 | — | — | — | — | 1 |
| 60.0 | FrontGeometry | 10/10 | 76.198 | -6.113 | 6.439 | 0.320 | 10 |
| 60.0 | M1Map | 10/10 | 74.977 | -7.334 | 7.538 | 0.174 | 10 |
| 60.0 | M4BlindSeed | 10/10 | 75.994 | -6.317 | 6.327 | 0.219 | 10 |
| 60.0 | M5Map | 10/10 | 76.198 | -6.113 | 6.419 | 0.196 | 10 |
| 60.0 | RGBYDepth | 10/10 | 77.323 | -4.988 | 4.988 | 0.000 | 1 |
| 60.0 | LateFusion | 10/10 | 77.421 | -4.890 | 4.988 | 0.039 | 10 |
| 90.0 | TowerTransition | 0/10 | — | — | — | — | 1 |
| 90.0 | Cluster4 | 0/10 | — | — | — | — | 1 |
| 90.0 | FrontGeometry | 10/10 | 77.911 | -4.400 | 4.458 | 0.090 | 10 |
| 90.0 | M1Map | 4/10 | 79.858 | -2.452 | 2.569 | 0.081 | 5 |
| 90.0 | M4BlindSeed | 10/10 | 77.258 | -5.053 | 5.053 | 0.091 | 10 |
| 90.0 | M5Map | 8/10 | 78.153 | -4.158 | 5.053 | 1.047 | 9 |
| 90.0 | RGBYDepth | 10/10 | -0.000 | -82.311 | 82.311 | 0.000 | 1 |
| 90.0 | LateFusion | 10/10 | 78.208 | -4.103 | 4.153 | 0.172 | 10 |

## 产物

- 原始表：`manifest.csv`、`events.csv`、`timelines.csv`
- 汇总表：`summary_by_bag_method.csv`、`summary_by_method.csv`
- 图：`error_boxplot.png`
- 图：`angle_heatmap.png`
- 图：`seed_dispersion.png`
- 图：`runtime.png`

分类带宽为轮毂真值高度±2 m：负误差是提前停升，正误差是越过轮毂后停升。本轮不评价真实制动距离、停稳位置或随后飞向轮毂的过程。
