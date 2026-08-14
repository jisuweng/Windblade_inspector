# 轮毂附近停靠算法设计

## 背景

`automatic_tower_profile_filter.py` 已实现塔筒剖面自动学习与点云剔除，能够在塔筒连续时逐帧更新塔筒模型，在塔筒过渡到轮毂/桨叶区域后冻结模型并外推 guidance。本方案在此基础上设计轮毂检测与停靠逻辑。

## 现有能力

| 能力 | 实现 |
|------|------|
| 塔筒轴线 + 半径剖面 | 逐 bin 拟合，尺度自学习，无先验 |
| 塔顶高度 H_top | 最高已确认 bin 的高度（冻结时记录） |
| 塔顶半径 R_ref | 顶部 5 个已确认 bin 的半径中位数 |
| 塔筒冻结事件 | 缺口 + 半径跳变 + 外层点三信号触发 |
| 外推 guidance | 冻结后按学习锥度向上延伸 |

## 核心挑战

1. **轮毂不在塔筒轴线上** — 过悬量 1.5~4m，方向由偏航角决定，未知。
2. **桨叶遮挡轮毂** — 垂直停下的桨叶与轮毂底部融合，水平桨叶挡住轮毂核心。
3. **泛用性** — 不同机型（2MW→10MW）、不同停机角，算法参数不能写死。

## 设计原则

### 原则一：用 R_ref 做尺度归一化

塔顶半径 R_ref 就是这台风机的"尺寸尺子"，所有空间阈值都写成它的倍数：

| 阈值 | 取值 |
|------|------|
| 轮毂搜索水平范围 | 6.0 × R_ref |
| 轮毂搜索高度带 | max(4·R_ref, guidance lookahead) |
| 密度体素尺寸 | 0.25 × R_ref |
| 轮毂候选轴心容差 | 2.0 × R_ref |
| 辐条验证内外半径 | [1·R_ref, 3·R_ref] |
| 停止安全距离 | max(绝对安全距, 0.25×R_ref) |
| 兜底停止高度 | H_top + 1.0×R_ref |
| 轮毂确认漂移容差 | 0.5 × R_ref |

### 原则二：用密度峰定位轮毂，不用轴线

轮毂是实心稠密结构（体积密度高），机舱是细长"脊"（密度分布呈条状），桨叶是薄片。密度峰在所有停机角下都指向轮毂，不受过悬量方向影响。

### 原则三：用桨叶辐条汇合验证轮毂，不用形状

3 支桨叶根部永远在轮毂处汇合。验证方式：以密度峰候选点 Hc 为球心，在 [R_ref, 3·R_ref] 壳层内检测是否存在 ≥ 2 个分离的方位角辐条方向。这个性质对停机角不敏感——停机角只改变辐条指向哪个方位，不改变汇合的事实。

| 停机角 | 表现 | 判别效果 |
|--------|------|----------|
| 一支垂直向下 | 桨叶根部与塔顶融合 | 密度峰仍指向轮毂（根部薄、轮毂实心）；停止高度估计偏保守 |
| 一支垂直向上 | 上方多一条细长结构 | 辐条验证计入，不影响汇合点定位 |
| 一支水平指向无人机 | 挡住轮毂中心一部分 | 另外两支根部 + 轮毂其余面仍产生密度峰 |
| 两支同时可见 | 两个分离簇 | 都指向同一汇合点，验证通过 |
| 旋转中 | 逐帧稀疏 | 多帧一致性过滤 |

## 状态机扩展

在现有状态 `LEARNING_TOWER → TOWER_FROZEN` 之后新增：

```
TOWER_FROZEN
    │
    ├── 逐帧搜索轮毂候选
    │       │
    │       ├── 未检测到 → 继续爬升
    │       │
    │       └── 候选通过 → HUB_TRACKING（EMA 平滑 Hc）
    │                           │
    │                           ├── 丢失 → 退回 TOWER_FROZEN
    │                           │
    │                           └── 连续 K 帧漂移 < 0.5·R_ref → HUB_CONFIRMED
    │                                                           │
    │                                                           └── UAV z ≥ hub_z − 安全距离 → STOP
    │
    └── 爬到兜底高度仍未确认 → 按塔顶高度保守停止
```

## 单帧轮毂候选检测算法

### 输入

- 当前帧点云 xyz
- 塔筒模型 model（含 center_xy, R_ref, H_top, guidance_radii）
- 无人机 odometry

### 第 1 步：提取塔顶质量

```
z_min = H_top - 1 × bin_size
z_max = H_top + max(4.0 × R_ref, guidance_lookahead)
radial = ||xy - model.center_xy||

candidate_region = xyz[
    (z >= z_min) & (z <= z_max) &
    (radial <= 6.0 × R_ref)
]
```

搜索范围以塔筒轴线为中心的大圆盒，足够覆盖任何机型的过悬量 + 机舱长度。不预设轮毂在轴线上。

### 第 2 步：密度峰候选

```
voxel_size = 0.25 × R_ref
将 candidate_region 体素化，统计每体素点数
取点数最高的体素簇（连通域）的加权质心 → Hc = (cx, cy, cz)
```

轮毂是唯一产生致密球状点云的部件。机舱也可以产生点，但密度分布是条形"脊"，孤立峰值强度不如轮毂。

**密度峰质量评估**：

```
peak_density = 峰值体素点数 / 体积
若 peak_density < 阈值（相对量，需实测标定）→ 本帧无候选，return None
```

### 第 3 步：辐条汇合验证

```
以 Hc 为球心：
  inner_shell = 点距 Hc 在 [1·R_ref, 3·R_ref] 内的点
  将 inner_shell 的点按 XY 方位角排序
  
  方位角聚类（滑动窗口，窗口=30°，步长=15°）：
    统计每个窗口内的点数
    取点数最高的 3 个窗口作为"辐条候选方向"
  
  检查：
    - 至少存在 2 个分离的辐条方向（方向夹角 ≥ 60°）
    - 每个辐条方向的点数 ≥ N_min
    - 辐条间的间隙（低点区域）确实存在
  
  若不满足 → 这是单支桨叶或机舱一角，不是轮毂，return None
```

关键：单支桨叶只产生一个方向的质量集中；轮毂 + 多支桨叶根部产生 ≥ 2 个方向的辐条。

### 第 4 步：轮毂底缘估计

```
hub_bottom_z = 第 1 步候选区域内，密度峰下方最近一个密度突降 bin 的高度
平滑：EMA(hub_bottom_z, alpha=0.3)
```

轮毂底缘比轮毂中心更稳定——中心会随无人机上升、可见面增多而漂移，底缘不变。

### 伪代码汇总

```
def detect_hub_candidate(xyz, model):
    if model is None or not model.confirmed:
        return None
    
    R_ref = median(model.radii[top 5 confirmed bins])
    H_top = model.origin_z + (max(model.confirmed) + 0.5) * model.bin_size
    
    # Step 1: search region
    z_min = H_top - model.bin_size
    z_max = H_top + max(4.0 * R_ref, guidance_lookahead)
    radial = norm(xyz[:,:2] - model.center_xy, axis=1)
    mask = (xyz[:,2] >= z_min) & (xyz[:,2] <= z_max) & (radial <= 6.0 * R_ref)
    region = xyz[mask]
    if len(region) < min_points:
        return None
    
    # Step 2: density peak
    voxel_size = 0.25 * R_ref
    voxel_keys = floor(region / voxel_size).astype(int)
    _, counts = unique(voxel_keys, axis=0, return_counts=True)
    peak_voxel = voxel_keys[argmax(counts)]
    peak_mask = all(voxel_keys == peak_voxel, axis=1)
    Hc = average(region[peak_mask], axis=0)  # weighted centroid
    
    # Step 3: spoke verification
    inner = region[norm(region - Hc, axis=1) <= 3.0 * R_ref]
    inner = inner[norm(inner - Hc, axis=1) >= 1.0 * R_ref]
    if len(inner) < min_spoke_points:
        return None
    angles = arctan2(inner[:,1] - Hc[1], inner[:,0] - Hc[0])
    # sliding window azimuth clustering
    n_spokes = count_separated_azimuth_clusters(angles, min_separation=60°)
    if n_spokes < 2:
        return None
    
    # Step 4: bottom edge estimate
    hub_bottom_z = estimate_bottom_edge(region, Hc)
    
    return HubCandidate(center=Hc, bottom_z=hub_bottom_z, ...)
```

## 停止规则

### 正常停止

```
条件: UAV z ≥ hub_bottom_z − max(absolute_safety, 0.25 × R_ref) 连续 K 帧
动作: 发送 STOP，发布 hub_reference（轮毂中心 + 实测半径）
      若机头需指向轮毂方向，使用 hub_reference 而非 axis_reference
```

### 兜底停止

```
条件: UAV z ≥ H_top + 1.5 × R_ref 且仍无 HUB_CONFIRMED
动作: 按塔顶高度保守停止，保证不过冲轮毂
```

## 新发布话题

| 话题 | 类型 | 内容 |
|------|------|------|
| `/wtb/tower_profile/hub_reference` | PointStamped | 轮毂中心 (x,y,z) + 实测半径 (存储在 unused 字段或独立话题) |
| `/wtb/tower_profile/hub_detected` | Bool (latched) | 轮毂已确认标志，供飞行控制器切换参考点 |

## 参数汇总（可调）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| hub_voxel_size_ratio | 0.25 | 密度体素尺寸 = 比值 × R_ref |
| hub_search_horizontal_ratio | 6.0 | 搜索水平范围 = 比值 × R_ref |
| hub_search_height_ratio | 4.0 | 搜索高度带 = 比值 × R_ref |
| hub_spoke_inner_ratio | 1.0 | 辐条验证内半径 = 比值 × R_ref |
| hub_spoke_outer_ratio | 3.0 | 辐条验证外半径 = 比值 × R_ref |
| hub_min_spokes | 2 | 最少辐条方向数 |
| hub_spoke_min_separation_deg | 60 | 辐条间最小夹角 |
| hub_confirm_frames | 5 | 轮毂确认所需连续帧数 |
| hub_drift_tolerance_ratio | 0.5 | 帧间漂移容差 = 比值 × R_ref |
| hub_stop_safety_ratio | 0.25 | 停止安全距离 = 比值 × R_ref |
| hub_fallback_height_ratio | 1.5 | 兜底停止 = H_top + 比值 × R_ref |

## 参考切换逻辑

```
TOWER_FROZEN 及之前:
  /wtb/tower_profile/reference        → 塔筒轴线 + 当前高度半径（已有）
  /wtb/tower_profile/axis_reference   → 塔筒顶端（已有）
  飞行控制器绕塔筒轴线转

HUB_CONFIRMED 之后:
  /wtb/tower_profile/hub_reference    → 轮毂中心 + 实测半径（新增）
  飞行控制器切换为绕轮毂转
```

## 不依赖的先验清单

- 不依赖轮毂直径 / 半径绝对值
- 不依赖轮毂中心高度
- 不依赖过悬量 (overhang)
- 不依赖机舱朝向 / 偏航角
- 不依赖停机角
- 不依赖桨叶长度
- 不依赖风机额定功率 / 机型
- 不依赖塔筒高度

所有尺度参数均通过 R_ref 从实测塔筒剖面自动导出。
