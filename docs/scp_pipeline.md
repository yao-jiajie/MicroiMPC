# SCP 碰撞约束重新线性化 pipeline

本文写「每个受约束结点用自己的一阶模型」这条实验链在代码里的完整流程。
实测数字与结论见 [experiments.md](experiments.md#scp每个碰撞结点都要重新线性化吗2026-09-17)；
几何合同见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

## 定位与边界

- **实验功能，默认关闭**：`CbfConfig::scp_iterations = 1`、`CbfConfig::scp_stride = 1`。
  打开后也不改变求解器选择（OSQP / Clarabel）、限幅、发送门禁或状态写回。
- 严格说是 **SCP（顺序凸化）不是 SQP**：没有 merit function、线搜索或信赖域，
  也不是把锚点当变量一起优化；锚点固定为上一趟求解预测的结点位置，
  固定最多 `scp_iterations - 1` 趟重锚加重解。
- 适用场景是长时域（N=16，最长 256 ms）；N=1 单结点不适用，见文末边界。

## 为什么做

现有实现每个窗只在当前 command 位形 `q0` 查一次 MORA，得到一对
`(h0, g0)`，所有受约束结点共用一个一阶外推：

$$
h(q_k)\;\approx\;h_0+g_0^\top(q_k-q_0).
$$

结点越远（64 / 128 / 192 / 256 ms），这个单锚的误差和保守性越大。
SCP 让被选中的结点用它们各自位置上的 `(h_s, g_s)`，并用
`scp_stride`（像碰撞检测的 `constrained_step_stride` 一样隔几步做一次）
控制查询成本。

## 数学形式

重锚步 $s$ 的结点为 $k_s$，锚点为上一趟解预测的 $q_s$：

$$
h_s+g_s^\top\!\left(q_{k_s}-q_s\right)\;\ge\;\varepsilon .
$$

把预测位置写成「已知自由响应 + 待解 jerk 贡献」
$q_{k_s}=q_0+\text{free}+Bw$，整理成对决策 $w$ 的线性行：

$$
g_s^\top Bw\;\ge\;\varepsilon-h_s+g_s^\top(q_s-q_0)-g_s^\top \text{free}.
$$

于是相对 q0 行只有三处不同：A 的系数用 $g_s$、右边用 $h_s$、再多一项
锚点位移 $g_s^\top(q_s-q_0)$。`CbfRow` 用 `step_h / step_grad /
step_anchor / step_anchored` 承载这些按步数据（`cbf_row.h`）。

## 每窗数据流

1. **一次基础查询。** `MicroiMPC::collectCbfRows()` 在 `q0` 调一次
   `CollisionQuery::queryCbfRows()`，得到 `(h0, g0)`、刹车裕度与（可选的）
   soft-min 聚合；A 的稀疏结构在构造时已按 `max_rows` 预留。
2. **第一趟解。** `PositionMpc::compute()` 按 q0 锚装配 A 的值与 `l/u`，
   求解后把整个预测计划写进 `MpcOutput::predicted_knots` /
   `predicted_velocities`（k = 1..N，`position_mpc.cpp`）。
3. **SCP 循环**（`MicroiMPC::computeStep()`，仅当
   `scp_iterations > 1` 且当窗有激活行）：
   - **重锚** `MicroiMPC::reanchorCbfRows(plan)`：对每个激活行、每个被
     `scp_stride` 选中的受约束步（`s % stride == 0`，末步必含）：
     - 取 `q_s = predicted_knots[k_s-1]`，转模型空间后再次
       `queryCbfRows()`；
     - 跨位形匹配同一接触：同 `link_index` + 同自碰标志，且 `h` 与原行
       最接近（|Δh| ≤ 0.1 m）；匹配不上就保留 q0 锚；
     - 裕度 `brakeAwareMargin(h_s, |g_s|, -g_s·v_cmd)` 用当前 command
       速度，和基础行同一策略——这一趟只改线性化点；
     - 写入 `step_*` 并把 `step_anchored[s]` 置 1；stride 跳过或匹配失败的
       步保持基础值、`step_anchored = 0`，等价于 q0 锚。
   - **重解**：`PositionMpc::compute()` 再解一次；QP 结构不变，只有 A 的
     值和 `l` 变。若重解失败，保留上一趟的解继续后面流程。
4. **后续不变**：Track 备刹验证、`SafetyLimiter`、解析状态写回、发送门禁
   与 1 ms 填充都只看到最终那一趟解。

## 旋钮

| 旋钮 | 默认 | 含义 |
| --- | --- | --- |
| `CbfConfig::scp_iterations` | 1 | 解的总趟数；1 = 现有单锚，2 = 重锚一次再解一次 |
| `CbfConfig::scp_stride` | 1 | 每隔几个**受约束步**重锚；末步必含。N=16 结点 {1,5,9,13,16} 时，5 = 只重锚首末 |
| `CbfConfig::constrained_step_stride` | 4 | 决定受约束结点集合本身（与 SCP 独立，别混） |

## 实测要点（细节见 experiments.md）

- N=16 单锚的预测 slack 2.99 mm；任何 stride 的重锚都把它压到 0，真实
  最小余量从 15.2 mm 收紧到 11.5–12.4 mm（stride ≥ 2）或 7.3 mm（全结点），
  全程为正。
- **不必每步都做**：stride 5（首末两点）就拿到主要收益，墙钟与全结点
  重锚同量级（约 5.8 vs 7.1 ms mean），瓶颈在两趟求解与更长的屏障激活
  时间，不是查询次数。

## 已知边界与待办

- **N=1 不适用**：锚点是上一趟的预测，只重解一次时若结点移动，对旧锚的
  外推可能乐观；探针在放宽 slack 停止线后曾出现 24.7 mm 真实穿透。要做
  单结点 SCP，必须先迭代到锚点自洽或加信赖域/步长限制。
- 未做：锚点收敛判据、每趟解的真实余量复核、slack 停止线重标定、
  与 soft-min 聚合的交互（聚合改变行数，匹配按行组进行）。
- 成本模型：每趟 × 每个激活行 × 每个选中结点一次 MORA 查询，外加一次
  QP 解；开之前先按 `scp_stride` 估算查询预算。

## 复现

```bash
# 单锚基线（N=16）
PYTHONPATH=build-clarabel python3 tools/probe_dual_arm_horizon.py \
  --horizon 16 --scp 1 --dense --output /tmp/scp_base.json
# 隔 5 步重锚（首末两点）
PYTHONPATH=build-clarabel python3 tools/probe_dual_arm_horizon.py \
  --horizon 16 --scp 2 --scp-stride 5 --dense --output /tmp/scp_s5.json
```

工具会按 1 ms 解析样本复核真实余量；原始 JSON 在
`/tmp/opencode/scp_stride/`，不作为永久资产。
