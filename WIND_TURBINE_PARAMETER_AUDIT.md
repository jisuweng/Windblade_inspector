# 风机巡检流水线参数审计（核心版）

更新日期：2026-07-22

## 1. 结论

审计范围：

1. `scripts/automatic_tower_profile_filter.py`
2. `scripts/tower_profile_velocity_climb.py`
3. `scripts/cluster_stop_climb.py`
4. `scripts/blade_inspection_pipeline_not_import.py`
   - `BladeHubFrontDetector`
   - `FermatHubOptimizer`
   - `BladeRestAngleEstimator`

参数统计：

| 类型 | 数量 | 说明 |
|---|---:|---|
| 命令行参数声明 | 136 | 包括 `--foo/--no-foo` 这种指向同一变量的正反开关 |
| ROS 私有参数 | 51 | `rospy.get_param()` |
| 叶片流水线固定常量 | 63 | 只能改源码，不能从启动命令覆盖 |
| 具名参数声明合计 | 250 | 上述三类之和；同一默认值出现在不同阶段时分别计数 |
| 未参数化算法启发式 | 32 组 | 表达式内的窗口、权重、比例和阈值 |

换风机标记：

| 标记 | 换风机后的含义 | 要求 |
|:---:|---|---|
| **⚠ C** | **直接依赖当前风机尺寸、轮毂/叶片几何、观察距离或地图布局，换风机后很可能失效** | 必须重新标定后才能飞 |
| **△ B** | 不直接绑定某台风机，但会受点云密度、噪声、飞控动态和运行频率影响 | 必须复核，必要时重标定 |
| **○ A** | 接口、日志、显示或算力上限，通常不随风机型号改变 | 确认接口一致即可 |
| **⚠ 机型假设** | 固定三叶片、120° 等结构假设 | 换成不同结构机型时必须修改算法 |

核心结论：**换风机前必须重新标定下面64项 C 级参数，并复核32组隐藏启发式和8项结构假设。** 接口、日志、Marker 和纯显示参数不再展开。

人工几何先验已全部移除：不再接受手工轮毂坐标、固定轮毂半径、默认轮毂坐标或默认转子法向；Fermat 缺少上游实时估计时只等待。

## 2. ⚠ 换风机后预计会出现问题的参数（C 级，共 64 项）

**本节六张表中的每一行都是 ⚠ C：不能直接沿用到另一台风机，必须在新模型上重新标定。** 每个逻辑参数独占一行；A/B级接口、显示和通用运行参数已省略。

### 2.1 塔筒建模与过滤（24 项）

代码：`scripts/automatic_tower_profile_filter.py`

| 序号 | ⚠ C 参数 | 当前默认值 | 受影响内容（必须重新标定） |
|---:|---|---:|---|
| 1 | `--bootstrap-z-min` | `0.5 m` | 初始建模相对高度下限 |
| 2 | `--bootstrap-z-max` | `30.0 m` | 初始建模相对高度上限 |
| 3 | `--bootstrap-range-min` | `3.0 m` | 初始建模水平距离下限 |
| 4 | `--bootstrap-range-max` | `35.0 m` | 初始建模水平距离上限 |
| 5 | `--radius-min` | `0.6 m` | 可接受塔筒半径下限 |
| 6 | `--radius-max` | `3.5 m` | 可接受塔筒半径上限 |
| 7 | `--min-height-span` | `6.0 m` | 塔筒模型最小覆盖高度 |
| 8 | `--max-profile-step` | `0.12 m` | 相邻高度箱允许的最大半径跳变 |
| 9 | `--tracking-lookahead` | `3.0 m` | 在线塔筒轮廓向上预测范围 |
| 10 | `--max-taper-per-meter` | `0.04 m/m` | 塔筒每米允许的最大收缩率 |
| 11 | `--max-radius-increase` | `0.06 m` | 在线更新允许的最大半径增量 |
| 12 | `--occlusion-monitor-z-window` | `3.0 m` | 塔顶遮挡检测的垂直半窗口 |
| 13 | `--occlusion-outer-margin` | `0.30 m` | 塔面外侧结构的起算距离 |
| 14 | `--occlusion-max-radial-offset` | `3.0 m` | 参与遮挡判断的最大径向偏移 |
| 15 | `--occlusion-min-missing-bins` | `2` | 判断塔筒断层所需缺失高度箱数 |
| 16 | `--occlusion-radius-jump` | `0.35 m` | 判断半径突变的阈值 |
| 17 | `--occlusion-min-jump-bins` | `2` | 半径突变所需高度箱数 |
| 18 | `--occlusion-guidance-lookahead` | `4.0 m` | 冻结后塔筒模型向上延伸距离 |
| 19 | `--confirmed-inner-margin` | `0.30 m` | 已确认塔面内侧删除宽度 |
| 20 | `--confirmed-outer-margin` | `0.25 m` | 已确认塔面外侧删除宽度 |
| 21 | `--predicted-inner-margin` | `0.18 m` | 预测塔面内侧删除宽度 |
| 22 | `--predicted-outer-margin` | `0.15 m` | 预测塔面外侧删除宽度 |
| 23 | `--max-predicted-bins` | `4` | 插值或外推的最大高度箱数 |
| 24 | `remove_solid_tower` | `false` | 逻辑参数；CLI 用 `--remove-solid-tower` 设为真，用 `--remove-shell-only` 设为假 |

### 2.2 飞行与距离控制（9 项）

代码：`scripts/tower_profile_velocity_climb.py`

| 序号 | ⚠ C 参数 | 当前默认值 | 受影响内容（必须重新标定） |
|---:|---|---:|---|
| 1 | `--front-min-range` | `2.0 m` | 前方候选点最近距离 |
| 2 | `--front-max-range` | `40.0 m` | 前方候选点最远距离 |
| 3 | `--front-half-width` | `6.0 m` | 前方点云水平半窗口 |
| 4 | `--front-z-window` | `5.0 m` | 前方点云垂直半窗口 |
| 5 | `--front-nearest-slab` | `1.2 m` | 最近回波层厚度 |
| 6 | `--surface-distance` | `15.0 m` | 无人机与塔面的目标距离 |
| 7 | `--min-surface-distance` | `5.0 m` | 与塔面的最小安全距离 |
| 8 | `--disable-x-hold` | `false` | 是否关闭绑定当前地图布局的世界 X 保持 |
| 9 | `--target-height` | `None` | 可选的绝对停止高度 |

### 2.3 爬升停车（3 项）

代码：`scripts/cluster_stop_climb.py`

| 序号 | ⚠ C 参数 | 当前默认值 | 受影响内容（必须重新标定） |
|---:|---|---:|---|
| 1 | `--cluster-radius` | `1.20 m` | 点云连通聚类邻域 |
| 2 | `--blade-angle-tolerance-deg` | `55°` | PCA 转子平面内三个方向相对 120° 的容差 |
| 3 | `--post-detection-climb-distance` | `2.0 m` | 确认转子后继续爬升的距离 |

聚类优先使用 `sklearn.cluster.DBSCAN(min_samples=1, algorithm="kd_tree")`；若独立部署缺少 scikit-learn，则自动回退到 SciPy `cKDTree` 连通分量实现。两者的几何连通语义一致，但 Jetson 实时运行应优先确认使用了 DBSCAN 快速路径。

点云密度相关的 B 级防误停门槛为：`--min-direction-points=12`（三个方向各自满足，因此至少36个有效体素点）和 `--min-direction-concentration=0.90`。`confirm_frames` 只累计严格连续的成功帧；任意空云或拟合失败帧都会清零命中计数。

### 2.4 粗轮毂与转子平面 ROS 参数（10 项）

代码：`BladeHubFrontDetector`

| 序号 | ⚠ C 参数 | 当前默认值 | 受影响内容（必须重新标定） |
|---:|---|---:|---|
| 1 | `~target_distance` | `15.0 m` | 最终轮毂法向目标距离 |
| 2 | `~max_range` | `150.0 m` | 输入点云最大量程 |
| 3 | `~body_half_x` | `1.2 m` | 无人机机体包围盒 X 半尺寸 |
| 4 | `~body_half_y` | `1.2 m` | 无人机机体包围盒 Y 半尺寸 |
| 5 | `~body_half_z` | `0.7 m` | 无人机机体包围盒 Z 半尺寸 |
| 6 | `~hub_radius_ratio` | `0.10` | 点云自估计轮毂半径与转子尺度之比 |
| 7 | `~axis_convergence_tolerance` | `2.5 m` | 三条叶片轴的最大汇聚误差 |
| 8 | `~max_normal_view_angle_deg` | `15°` | 转子法向与观察视线最大夹角 |
| 9 | `~max_lateral_angle_deg` | `12°` | 无人机偏离正视方向的最大角度 |
| 10 | `~hub_circle_search_ratio` | `0.22` | 轮毂圆搜索半径与转子尺度之比 |

### 2.5 粗轮毂与转子平面固定常量（9 项）

代码：`BladeHubFrontDetector`

| 序号 | ⚠ C 常量 | 当前默认值 | 受影响内容（必须重新标定） |
|---:|---|---:|---|
| 1 | `PLANE_RANSAC_DISTANCE_M` | `0.35 m` | 转子平面 RANSAC 内点距离 |
| 2 | `PLANE_RANSAC_MAX_HUB_DISTANCE_M` | `0.60 m` | 候选平面经过粗轮毂的容差 |
| 3 | `ROTOR_PLANE_HALF_THICKNESS_M` | `1.2 m` | 转子候选平面的宽松半厚度 |
| 4 | `BLADE_FINAL_PLANE_DISTANCE_M` | `0.45 m` | 最终叶片点到转子平面的最大距离 |
| 5 | `BLADE_CORRIDOR_MIN_WIDTH_M` | `0.35 m` | 叶片轴走廊最小宽度 |
| 6 | `BLADE_CORRIDOR_MAX_WIDTH_M` | `2.50 m` | 叶片轴走廊最大宽度 |
| 7 | `HUB_CIRCLE_MAX_CORRECTION_M` | `4.0 m` | 轮毂圆心相对叶片轴交点的最大修正 |
| 8 | `HUB_CIRCLE_FAMILY_DISTANCE_M` | `0.75 m` | 多帧轮毂圆候选的合并距离 |
| 9 | `HUB_CIRCLE_MAX_FAMILY_STD_M` | `0.25 m` | 主轮毂圆候选族最大离散度 |

### 2.6 Fermat/BRI 优化（9 项）

代码：`FermatHubOptimizer`

| 序号 | ⚠ C 常量 | 当前默认值 | 受影响内容（必须重新标定） |
|---:|---|---:|---|
| 1 | `DELTA_D` | `0.3 m` | 沿转子法向的搜索步长 |
| 2 | `N_STEPS` | `10` | 沿法向的搜索层数 |
| 3 | `RING_RADIUS` | `8.0 m` | BRI 基准搜索圆环半径 |
| 4 | `RING_RADIUS_OFFSETS` | `[-5,-4,-3,-2,-1,0,1] m` | 多圆环相对基准半径的偏移 |
| 5 | `BRI_DIST_THRESH` | `0.6 m` | 点到搜索圆环的捕获距离 |
| 6 | `DBSCAN_EPS` | `1.2 m` | BRI 聚类邻域半径 |
| 7 | `PLANE_HALF_DEPTH` | `2.5 m` | 转子平面预处理半厚度 |
| 8 | `HUB_RADIUS_THRESHOLD` | `1.5 m` | 排除轮毂附近 BRI 的半径 |
| 9 | `BRI_CENTER_RADIUS` | `5.0 m` | 分颜色叶片代表点半径 |

| 分类 | 数量 |
|---|---:|
| 塔筒建模与过滤 | 24 |
| 飞行与距离控制 | 9 |
| 爬升停车 | 3 |
| 粗轮毂与转子平面 ROS 参数 | 10 |
| 粗轮毂与转子平面固定常量 | 9 |
| Fermat/BRI 优化 | 9 |
| **合计** | **64** |

## 3. 隐藏启发式（32 组）

这些数值写在算法表达式中，不能通过命令行或 ROS 参数调整。

| 代码阶段 | 数量 | 最关键的隐藏规则 | 换机要求 |
|---|---:|---|---|
| 塔筒建模与过滤 | 12 | 最近8个高度箱、候选峰前5名、模型评分权重、中心优化步长 | 复核塔筒尺度和点云密度 |
| 飞行与距离控制 | 3 | 前表面取第5百分位、法向水平分量下限0.15 | 复核观察距离和点云形态 |
| 爬升停车 | 4 | 最大簇即转子、中心附近零半径点忽略、三方向固定初始化、总点数至少为单方向下限的3倍 | 必须用新轮毂和叶片点云验证 |
| 粗轮毂与转子平面 | 10 | 181个相位、P55远端点、轮毂圆半径比例3.5%～18%、圆周覆盖8/12 | 必须用新转子尺寸重新验证 |
| Fermat/BRI | 3 | 叶片径向8分箱、方向范数下限0.5、BRI去重尺度 | 复核新叶片根部点云 |
| **合计** | **32** | — | — |

## 4. 结构性硬编码（8 项）

| 硬编码假设 | 换机风险 |
|---|---|
| 固定三片叶片 | 两叶片或多叶片机型直接失效 |
| 叶片理论间隔固定为120° | 非三叶片机型直接失效 |
| 塔筒和爬升方向固定为世界 Z 轴 | 坐标约定变化时失效 |
| `map/world/odom` 部分逻辑直接比较，不做 TF | 坐标系不一致时结果错误 |
| 默认保持世界 X | 风机方位或地图布局变化时可能横向跑偏 |
| 转子法向符号固定朝向无人机 | 观察侧变化时需要验证 |
| 粗检测锁定后不再更新 | 锁错后只能重启节点 |
| Fermat 依赖红/绿/蓝 packed RGB | 上游颜色编码变化时无法识别叶片 |

## 5. 换风机最小标定顺序

| 顺序 | 标定内容 | 重点参数 |
|---:|---|---|
| 1 | 坐标和接口 | 点云/里程计 frame、Z 轴、速度坐标系 |
| 2 | 塔筒尺寸 | `radius-min/max`、建模范围、taper、删除 margin |
| 3 | 飞行距离 | `surface-distance`、`min-surface-distance`、速度限制 |
| 4 | 停车位置 | 聚类尺度、角度容差、确认后爬升距离 |
| 5 | 粗转子平面 | ROI、平面厚度、走廊宽度、轮毂比例、视角限制 |
| 6 | Fermat/BRI | 圆环半径、搜索层数、DBSCAN、BRI代表点半径 |
| 7 | 最终验证 | 用完整 rosbag 验证后再启用硬锁和自动位移 |

> `~target_distance=15 m` 与 `--surface-distance=15 m` 是两个独立参数，换机配置时必须同步检查。
