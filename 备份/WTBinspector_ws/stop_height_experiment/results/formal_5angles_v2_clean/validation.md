# 正式实验验证记录

- 正式实现哈希：`06bb1bb9e9b948ebf5260cb2675e50d8670122d0485b4a0aae2b290343948f9e`
- 矩阵：5 bags × 8 methods × 10 seeds = 400 events；实际 400，组合唯一数 400。
- 输入：5/5 manifest 有效，5 个 manifest 的配置哈希完全一致，均包含话题清单。
- 状态：`EARLY_TRIGGER=283`、`PASS_IN_BAND=7`、`NO_TRIGGER=110`；
  `INVALID_INPUT=0`、`PROCESS_TIMEOUT=0`、`LATE_TRIGGER=0`。
- 正式运行使用 `workers=5`，并固定
  `OPENBLAS_NUM_THREADS=1`、`OMP_NUM_THREADS=1`、`MKL_NUM_THREADS=1`、
  `OPENCV_FOR_THREADS_NUM=1`；运行时将 NumPy `RuntimeWarning` 升级为错误，
  全矩阵无此类错误。墙时 764.24 s。
- `TowerTransition`、`RGBYDepth`：每个 bag 的 10 个 seed 在事件字段和完整
  timeline 上完全一致（计时字段除外）。
- 同 seed 复现：以 030 bag、seed=7 独立重跑 8 种方法，事件字段和完整 timeline
  均与正式矩阵逐项一致（计时字段除外），配置哈希一致。
- 因果/隔离测试：7 项 runner 单元测试通过，覆盖 5 秒 burn-in、固定 10 Hz、
  每 trial 新实例、超时事件保留、未来帧隔离、真值隔离、并行结果稳定排序与
  失败事件完整计数。

首轮产物保留在相邻目录 `formal_5angles_v1_warned`。首轮暴露出三射线细化中
“上一轮方向 + 当前轮空直线中心”的残留状态；修复后全矩阵重跑。两轮算法事件
仅 `stopangle_030/M1Map/seed=9` 不同：修复前为提前触发，修复后为
`NO_TRIGGER`。本目录 v2 是最终正式结果。
