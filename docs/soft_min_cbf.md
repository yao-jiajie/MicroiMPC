# CBF 多碰撞候选的 LSE / Soft-Min 聚合

状态：已实现，默认关闭，`CbfConfig::soft_min_temperature_m = 0`。

本文按当前代码说明多碰撞候选的 Log-Sum-Exp（LSE）soft-min：数学定义、CBF 行、slack、执行顺序、对向约束、SCP 交互、数值边界和已有实验。

## 1. 目的和边界

同一个 link 可能对应多个碰撞候选。沿着关节轨迹运动时，最近候选可能从 pair A 切换到 pair B。若每次只使用最近的一条 CBF 行，梯度和 QP 解可能发生窗间跳变。

LSE 的目的：

1. 在同一个 link 的非对向候选之间平滑切换最近候选；
2. 用一个保守聚合行替代一组 raw CBF 行，减少 live rows 和预留 slack 的使用量。

LSE 不负责绕障、同伦选择、全局规划，也不提供连续时间整条轨迹的碰撞证明。对向约束必须保留为多行，让系统停住并通过 `opposing_rows` / `stalled` 上报。

## 2. 原始 CBF 行和符号

每条 `CbfRow` 主要包含：

| 符号 | 字段 | 含义 | 单位 |
| --- | --- | --- | --- |
| $h_i$ | `h` | 当前构型的 barrier clearance | m |
| $g_i$ | `grad` | $\nabla_q h_i$，关节空间梯度 | m/rad |
| $\dot h_i^{ext}$ | `external_h_dot_m_s` | 外部运动造成的 barrier 变化率 | m/s |
| $L_i$ | `link_index` | 同 link 分组键 | - |
| $a_i$ | `active` | row 是否有效 | bool |
| - | `is_self_collision` | 是否为自碰撞 | bool |

`h` 已经包含 CollisionQuery 的安全距离扣除。`finalize()` 随后可能继续扣除 brake margin，因此 LSE 使用的是 finalize 后的 $h$。

在预测 knot $k$ 上，原始 CBF 线性化行可以写成：

$$
h_i(q_a)+g_i(q_a)^T(q_k-q_a)+b_i^{ext}(k)+\xi_i\ge\epsilon_k.
$$

其中：

- $q_a$ 是线性化 anchor，默认是当前 command $q_0$；
- $b_i^{ext}(k)$ 是外部运动项，静态场景为 0；
- $\epsilon_k = $ `margin_epsilon_m + margin_growth_per_step_m * k`；
- $\xi_i\ge0$ 是该 row 的 slack。

窗口内的决策是每轴常 jerk。令 $w$ 为缩放后的 jerk：

$$
q_k=q_0+v_0t_k+\frac12a_0t_k^2+B_kw.
$$

于是 CBF 行对 QP 仍是线性的：

$$
g_i^TB_kw+\xi_i
\ge
\epsilon_k-h_i-g_i^T(v_0t_k+\tfrac12a_0t_k^2)-b_i^{ext}(k).
$$

代码同时除以 `barrier_length_scale_m`，默认 10 mm。这只改变数值尺度，不改变物理约束。

## 3. LSE 聚合算法

对同一个 link 的 $K$ 条非对向 row，温度为：

$$
\tau=\texttt{soft\_min\_temperature\_m}>0.
$$

聚合 barrier：

$$
h_{lse}=-\tau\log\sum_{i=1}^{K}\exp(-h_i/\tau).
$$

代码使用最小值平移避免负 barrier 导致指数上溢：

$$
h_{min}=\min_i h_i,
\qquad
w_i=\exp(-(h_i-h_{min})/\tau),
$$

$$
s=\sum_iw_i,
\qquad
h_{lse}=h_{min}-\tau\log s.
$$

因为至少有一个 $h_i=h_{min}$，所以 $s\ge1$，指数输入不大于 0。

### 3.1 梯度和外部速度

barrier、梯度、外部速度必须使用同一组权重：

$$
g_{lse}=\frac{\sum_iw_ig_i}{\sum_iw_i},
$$

$$
\dot h_{lse}^{ext}=\frac{\sum_iw_i\dot h_i^{ext}}{\sum_iw_i}.
$$

不能只聚合 $h$，却继续使用某一条 raw row 的梯度，否则 barrier 值和约束方向不属于同一个局部模型。

### 3.2 保守性

令 $h_{min}=\min_i h_i$，则：

$$
h_{min}-\tau\log K\le h_{lse}\le h_{min}.
$$

LSE 不会把 clearance 变大，最多比最近候选再保守 $\tau\log K$。

例如 $K=2$、$\tau=2$ mm 时，最大额外保守量为：

$$
2\log2=1.386\text{ mm}.
$$

当某个候选远近明显时，其余候选权重接近 0；当候选距离接近时，权重连续交接。

## 4. 对向行保护

如果同一 link 的两条梯度满足：

$$
\frac{g_i^Tg_j}{\|g_i\|\|g_j\|}<-0.5,
$$

代码将它们视为 opposing rows，不进行 LSE。否则可能出现：

$$
g_i\approx-g_j
\quad\Longrightarrow\quad
w_ig_i+w_jg_j\approx0,
$$

聚合行失去有效避障方向。

当前顺序是：

1. `finalize()` 过滤、计算闭合速度、扣 brake margin、排序和截断；
2. `hasOpposingActiveRows()` 在聚合前计算 opposing 信号；
3. `aggregateSoftMin()` 聚合同 link 的非对向 row；
4. 对向组原样输出。

因此 soft-min 不会把夹逼状态隐藏掉。

## 5. 当前运行时调用链

```text
CollisionQuery::queryCbfRows(q_command)
    -> CbfConstraintBuilder::finalize()
       - inactive / 无效梯度过滤
       - h_dot = grad^T v_command + external_h_dot
       - brake margin
       - 按 h 从近到远排序
       - max_rows 截断
    -> hasOpposingActiveRows(raw_rows)
    -> aggregateSoftMin(raw_rows, temperature)
    -> MPCSolver::compute(..., cbf_rows)
```

LSE 发生在 `collectCbfRows()` 中、第一次 MPC 求解之前。温度小于等于 0 时原样返回；`link_index < 0` 的 row 不聚合。

### 5.1 当前实现需要审计的分组假设

`aggregateSoftMinImpl()` 通过连续的 `link_index` 片段分组：

```cpp
const int link = rows[i].link_index;
while (j < rows.size() && rows[j].link_index == link) {
    ++j;
}
```

而 `finalize()` 当前是全局按 `h` 排序。若不同 link 的 barrier 交错，同一个 link 的候选可能不连续，此时只能聚合连续片段，不能保证聚合该 link 的全部候选。

这不是文档假设可以绕过的问题，而是当前实现的审计项。需要通过 row dump 或单元测试确认 CollisionQuery 输出是否天然按 link 连续；若不能保证，正确实现应改成显式按 `(link_index, is_self_collision)` 分组，再在组内处理。

## 6. 聚合后的 CBF 行和 slack

聚合后，一个输出 row 对应一个 QP slack 槽位 $\xi_b$：

$$
h_{lse}+g_{lse}^T(q_k-q_a)+b_{lse}^{ext}(k)+\xi_b\ge\epsilon_k.
$$

当前 slack 的结构是：

- 每个 live CBF row 一个 slack；
- 该 slack 被该 row 的所有 constrained safety knots 共享；
- 该 slack 也被该 row 的 decay rows 共享；
- 未使用 row 的 slack 被锁定为 0；
- `max_slack` 是所有 row slack 的最大值，不是总和。

在其他动力学约束固定时，一个 row 的最优 slack 等价于覆盖该 row 在整个预测窗口中的最大违约：

$$
\xi_b\ge\max_{k\in\mathcal K_b}
\left[
\epsilon_k-h_{lse}-g_{lse}^T(q_k-q_a)-b_{lse}^{ext}(k)
\right]_+.
$$

### 6.1 Slack 代价

物理 slack 的代价是：

$$
J_{slack}=w_2\sum_b\xi_b^2+w_1\sum_b\xi_b.
$$

默认：

$$
w_2=10^6,\qquad w_1=10^3.
$$

线性项保证可行时最优 slack 为 0；二次项惩罚大 slack。

实现中：

$$
s_\xi=1/\sqrt{w_2},\qquad \xi_b=s_\xi\tilde\xi_b.
$$

默认 `slack_scale = 0.001 m`。QP 内部使用归一化变量，输出时乘回 `slack_scale`。live row 的 QP 结构为：

```text
xi >= 0
linear objective = slack_weight_linear * slack_scale
quadratic P      = 2 * slack_weight_quadratic * slack_scale^2
```

### 6.2 LSE 如何影响 slack

LSE 不修改 $w_1,w_2$，也不把 slack 放进指数。它通过以下路径间接影响 slack：

1. $h_{lse}\le h_{min}$，通常使 barrier 行更保守，可能提高所需 slack；
2. 多条 raw row 变成一条，多个独立 slack 变成一个共享 slack；
3. $g_{lse}$ 改变可行 jerk 方向，可能让实际最优 slack 增大或减小；
4. 对向组不合并，所以夹逼情况下仍保留多个 slack；
5. 共享 slack 要同时满足该 row 的多个预测 knot 和 decay row，通常由最大违约 knot 决定。

因此，LSE 后 slack 变小不等于安全约束变松；slack 变大也不一定等于最近距离变差。必须同时看 barrier、梯度方向、row 数、`max_slack`、真实距离和求解器状态。

## 7. Safety、decay 和 SCP

一个聚合 row 可能同时产生预测安全行和 decay 行。默认 decay 只约束首个预测步：

$$
h(q_{k+1})\ge(1-\gamma)h(q_k)-\xi_b.
$$

安全行和 decay 行共享同一个 row slack，不是各自独立购买 slack。`decay_full_horizon=true` 时会产生更多 decay 行，但仍共享该 slack。

当 `scp_iterations > 1` 时：

1. 第一次 MPC 使用 `collectCbfRows()` 得到的 LSE row；
2. 预测 knot 查询几何；
3. `reanchorCbfRows()` 按 `link_index` 和 self-collision 标志寻找候选；
4. 更新 `step_h`、`step_grad`、`step_external_h_dot`、`step_anchor`；
5. 再次求解。

当前 SCP re-anchor **不会在每个预测 knot 重新执行完整 LSE 聚合**。因此 “LSE + SCP” 不等价于每个 knot 都重新构造完整 soft-min 场；最近 pair 在预测期间切换时，需要单独验证匹配结果。

## 8. `max_rows` 和截断

`MPCSolver` 按 `cbf.max_rows` 预留固定稀疏结构。运行时：

1. `finalize()` 先按 barrier 从近到远保留最多 `max_rows` 条 raw row；
2. LSE 再对保留下来的 row 聚合；
3. 未使用的 slack 槽位锁定为 0。

被截掉的候选不会进入 LSE。因此“closest-first 截断”是否足够安全，取决于被丢弃的候选是否可能有更大的闭合速度或更关键的几何方向。动态障碍实验应特别记录这一点。

## 9. 数值边界

温度单位是米。

温度太小：

- 接近 hard min；
- 平滑收益弱；
- 最近 pair 变化时仍可能快速交接。

温度太大：

- 保守偏差 $\tau\log K$ 增大；
- 更多方向被混合；
- slack、停滞和跟踪偏差可能增大。

代码使用 $h_{min}$ 平移后的指数，且当 `sum` 非有限或不大于 1 时退回保留组内第一条 row。

对向阈值由 `rowsOppose()` 统一管理，默认是单位梯度点积小于 `-0.5`。

## 10. 已有单元测试

文件：`tests/test_cbf_mpc.cpp`。

### `SoftMinAggregatesPerLinkAndStaysConservative`

验证同 link 合并、不同 link 不合并、

$$
h_{min}-\tau\log K\le h_{lse}\le h_{min},
$$

以及同方向梯度保持原方向。

### `SoftMinNeverFoldsOpposingRows`

相反梯度不会合并，输出仍为两条 raw row。

### `SoftMinHandsOverWhenTheCloserPairCrosses`

两条同方向候选的 clearance 交叉时，输出保持一条 row，barrier 在理论保守区间内，梯度不跳变。

### `SoftMinLoopStopsBeforeTwoWallsWithOneRow`

两个相距 2 mm 的墙被聚合成一个 row，验证 row 数为 1，控制不会穿过安全侧。

## 11. 已有实验

### 11.1 参数扫参：0 / 5 / 20 / 50 mm

`docs/experiments.md` §8.16 记录了当前 16×16 完整闭环扫参：

- 0 mm 与 5 mm 总体结果接近；
- 20 mm 与 50 mm 的保守偏差明显增大；
- 记录到的 slack 增幅约为 7.5 mm / 21.9 mm；
- 当前默认保持 soft-min 关闭。

这个实验不是只改变 LSE 的纯数学实验，还包含完整线性化、solver 容差、jerk 代价和实时接受规则，因此只能用于工程参数选择，不能单独归因全部差异给 LSE。

### 11.2 同 link near-tie 扫描

工具：`tools/probe_softmin_case.cpp`。扫描 park 到 deep-through 的关节直线和四组 jitter，默认报告同组最近两候选距离差小于 3 mm 的 pose。

已有结果：

- 单臂/带工具场景出现过 gap 2.61、2.44、0.86、0.60、0.08 mm 等 near-tie；
- 双臂 `assets/dual_demo` 扫描 404 个 pose，`gap < 3 mm` 的同 link near-tie 为 0。

因此不能把单臂工具场景中的 LSE 收益直接外推到双臂 12d；双臂 demo 的这次扫描没有发现 LSE 的典型触发场景。

### 11.3 Crossing horizon=1 探针

已有文件：

```text
/tmp/opencode/soft12d_s0_scp1.json
/tmp/opencode/soft12d_s0.002_scp1.json
/tmp/opencode/soft12d_s0.005_scp1.json
/tmp/opencode/soft6d_s0_scp1.json
/tmp/opencode/soft6d_s0.002_scp1.json
/tmp/opencode/soft6d_s0.005_scp1.json
```

这组数据不能作为有效的 LSE A/B 结论：0、2、5 mm 都在相同阶段遇到速度/jerk 物理可行性冲突或 primal infeasible，失败根因是 horizon=1 下的基础运动学可行性，而不是温度差异。

## 12. 推荐的隔离实验

固定：

```text
同一 scene snapshot
同一 q0 / v0 / a0
同一 nominal window
同一 QP backend、容差和迭代上限
同一 max_rows、CBF stride、brake margin、external motion
同一 SCP iteration / stride
只改变 soft_min_temperature_m
```

每个窗口记录：

| 指标 | 用途 |
| --- | --- |
| raw row 数 / aggregated row 数 | LSE 是否真的减少了行 |
| 每组 $h_{min}$、$h_{lse}$ | 验证保守性 |
| $\tau\log K$ | 理论保守上界 |
| 权重、梯度夹角、$\|g_{lse}\|$ | 检查方向混合和抵消 |
| `opposing_rows` / `stalled` | 检查对向保护 |
| `max_slack` 和 slack 对应 row | 定位安全约束购买量 |
| 线性化 barrier / 真实最小距离 | 区分模型与几何 |
| jerk jump、solver time、QP status | 检查平滑收益和代价 |

建议温度：

```text
0, 0.5 mm, 1 mm, 2 mm, 5 mm, 10 mm
```

并按候选 gap 分层：

```text
gap > 10 mm
3 mm < gap <= 10 mm
1 mm < gap <= 3 mm
gap <= 1 mm
```

只有在 `gap <= 3 mm` 的窗口内同时观察到 row 交接更平滑、jerk jump 减少或 solver 行为改善，才能确认 LSE 对目标问题有效。

## 13. 当前结论和待审查项

已由代码和单测支持：

1. LSE 只处理同 link、非对向候选；
2. 聚合 barrier 不大于原始最小 barrier；
3. barrier、梯度和外部速度使用同一组权重；
4. 对向 row 在聚合前识别并原样保留；
5. 聚合后每个输出 row 使用一个共享 horizon-wide slack；
6. LSE 不修改 slack 权重，只通过 barrier、梯度和 row 数间接影响 slack。

仍需审查：

1. `finalize()` 全局按 $h$ 排序，而聚合器按连续 `link_index` 片段处理，是否会漏聚合；
2. `max_rows` 截断是否可能丢掉高速闭合的候选；
3. SCP 预测 knot 是否需要重新执行完整 LSE；
4. 双臂真实轨迹中是否存在足够多的同 link near-tie；
5. 真实连续采样距离是否与线性化 `min_predicted_h` 一致。

## 14. 代码索引

| 内容 | 路径 |
| --- | --- |
| LSE 实现 | `src/cbf/cbf_constraint_builder.cpp` |
| 配置 | `include/microi_mpc/cbf/cbf_config.h` |
| 运行时顺序 | `src/runtime/microi_mpc.cpp` |
| QP CBF / slack | `src/mpc/mpc_solver.cpp` |
| row 数据结构 | `include/microi_mpc/cbf/cbf_row.h` |
| 单元测试 | `tests/test_cbf_mpc.cpp` |
| near-tie 扫描 | `tools/probe_softmin_case.cpp` |
| 参数实验 | `docs/experiments.md` §8.16 |
