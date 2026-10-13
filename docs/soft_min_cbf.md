# CBF 多碰撞候选的 LSE / Soft-Min 聚合

状态：已实现，默认关闭，`CbfConfig::soft_min_temperature_m = 0`。

本文说明多个碰撞候选的对数求和指数（Log-Sum-Exp，LSE）软最小聚合：数学定义、CBF 约束行、松弛变量、执行顺序、对向约束、序列凸规划（SCP）交互、数值边界和已有实验。

## 1. 目的和边界

同一个 link 可能对应多个碰撞候选。沿着关节轨迹运动时，最近候选可能从 pair A 切换到 pair B。若每次只使用最近的一条 CBF 行，梯度和 QP 解可能发生窗间跳变。

LSE 的目的：

1. 在同一个 link 的非对向候选之间平滑切换最近候选；
2. 用一条保守聚合约束替代一组原始 CBF 约束，减少活动约束及松弛变量槽位的使用量。

LSE 不负责绕障、同伦选择、全局规划，也不提供连续时间整条轨迹的碰撞证明。对向约束必须保留为多行，让系统停住并通过 `opposing_rows` / `stalled` 上报。

## 2. 原始 CBF 行和符号

每条 `CbfRow` 主要包含：

| 符号 | 字段 | 含义 | 单位 |
| --- | --- | --- | --- |
| $h_i$ | `h` | 当前构型的屏障余量 | m |
| $g_i$ | `grad` | $\nabla_q h_i$，关节空间梯度 | m/rad |
| $\dot h_i^{ext}$ | `external_h_dot_m_s` | 外部运动造成的屏障值变化率 | m/s |
| $L_i$ | `link_index` | 同 link 分组键 | - |
| $a_i$ | `active` | 接触约束是否有效 | bool |
| - | `is_self_collision` | 是否为自碰撞 | bool |

`h` 已经包含 CollisionQuery 的安全距离扣除。`finalize()` 随后可能继续扣除 brake margin，因此 LSE 使用的是 finalize 后的 $h$。

在预测结点 $k$ 上，原始 CBF 线性化约束可以写成：

$$
h_i(q_a)+g_i(q_a)^T(q_k-q_a)+b_i^{ext}(k)+\xi_i\ge\epsilon_k.
$$

其中：

- $q_a$ 是线性化锚点，即查询距离与梯度的构型，默认是当前命令构型 $q_0$；
- $b_i^{ext}(k)$ 是外部运动项，静态场景为 0；
- $\epsilon_k = $ `safety.margin.epsilon_m + safety.margin.growth_per_step_m * k`；
- $\xi_i\ge0$ 是该约束所属接触对的共享松弛变量；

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

对同一连杆的 $K$ 条非对向接触约束，温度参数为：

$$
\tau=\texttt{soft\_min\_temperature\_m}>0.
$$

聚合屏障值：

$$
h_{lse}=-\tau\log\sum_{i=1}^{K}\exp(-h_i/\tau).
$$

代码先减去最小值，以避免负屏障值导致指数上溢：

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

屏障值、梯度和外部速度必须使用同一组权重：

$$
g_{lse}=\frac{\sum_iw_ig_i}{\sum_iw_i},
$$

$$
\dot h_{lse}^{ext}=\frac{\sum_iw_i\dot h_i^{ext}}{\sum_iw_i}.
$$

聚合 $h$ 时应同步聚合梯度，否则屏障值与约束方向不属于同一个局部模型。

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

代码将它们识别为对向约束（opposing rows），保留独立约束。否则可能出现：

$$
g_i\approx-g_j
\quad\Longrightarrow\quad
w_ig_i+w_jg_j\approx0,
$$

聚合行失去有效避障方向。

当前顺序是：

1. `finalize()` 过滤候选、计算闭合速度、扣除制动裕度、排序并截断到容量上限；
2. `hasOpposingActiveRows()` 在聚合前计算 opposing 信号；
3. `aggregateSoftMin()` 聚合同一连杆的非对向约束；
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

## 6. 聚合后的 CBF 约束与松弛变量

聚合后，每条输出约束对应一个 QP 松弛变量槽位 $\xi_b$：

$$
h_{lse}+g_{lse}^T(q_k-q_a)+b_{lse}^{ext}(k)+\xi_b\ge\epsilon_k.
$$

当前松弛变量的配置是：

- 每个接触对（约束槽位）一个松弛变量；
- 该变量由同一接触对在全部受约束安全结点上的软安全行共享；
- 该变量也由该接触对的软衰减行共享；
- 只要任一行族在该接触上有启用的软行，共享变量即允许非负；没有任何软行时才被锁定为 0；
- `max_slack` 是所有接触对松弛量的最大值。

给定预测轨迹时，一个接触对所需的最小松弛量，是其全部软约束在预测时域内的最大违约量（以零为下界）：

$$
\xi_b\ge\max_{k\in\mathcal K_b}
\left[
\epsilon_k-h_{lse}-g_{lse}^T(q_k-q_a)-b_{lse}^{ext}(k)
\right]_+.
$$

### 6.1 Slack 代价

以米为单位的松弛变量代价为：

$$
J_{slack}=w_2\sum_b\xi_b^2+w_1\sum_b\xi_b.
$$

默认：

$$
w_2=10^6,\qquad w_1=10^3.
$$

线性项在零处提供正的右导数，二次项加强对大松弛量的惩罚。只有在罚权重足够大等条件下，才能用精确罚理论论证最优松弛量归零；当前有限权重不能提供通用保证。

实现中：

$$
s_\xi=1/\sqrt{w_2},\qquad \xi_b=s_\xi\tilde\xi_b.
$$

默认 `slack_scale = 0.001 m`。QP 内部使用归一化变量，输出时乘回 `slack_scale`。活动约束的 QP 系数为：

```text
xi >= 0
linear objective = cbf.slack.weight_linear * slack_scale
quadratic P      = 2 * cbf.slack.weight_quadratic * slack_scale^2
```

### 6.2 LSE 如何影响松弛量

LSE 不修改 $w_1,w_2$，也不将松弛变量放入指数。它通过以下方式间接影响松弛量：

1. $h_{lse}\le h_{min}$ 通常使屏障约束更保守，可能提高所需松弛量；
2. 多条原始约束合并后，原先独立的松弛变量由一个共享变量替代；
3. $g_{lse}$ 改变可行 jerk 方向，可能增大或减小最优松弛量；
4. 对向约束组不合并，所以相向限制的情况下仍保留多个松弛变量；
5. 共享松弛变量要同时满足多个预测结点上的软安全行与软衰减行，给定轨迹时由最大违约量决定。

因此，聚合后松弛量变小不等于安全约束变松，松弛量变大也不一定表示真实最近距离减小。应同时检查屏障值、梯度方向、约束数量、`max_slack`、真实距离和求解器状态。

## 7. Safety、decay 和 SCP

一个聚合 row 可能同时产生预测安全行和 decay 行。默认 decay 只约束首个预测步：

$$
h(q_{k+1})\ge(1-\gamma)h(q_k)-\xi_b.
$$

同一接触对的软安全行和软衰减行共享一个松弛变量，各行没有独立的松弛变量。`decay.knots=ALL` 时会产生更多衰减行，但仍共享该变量。

当 `scp_iterations > 1` 时：

1. 第一次 MPC 使用 `collectCbfRows()` 得到的 LSE row；
2. 预测 knot 查询几何；
3. `reanchorCbfRows()` 按 `link_index` 和 self-collision 标志寻找候选；
4. 更新 `step_h`、`step_grad`、`step_external_h_dot`、`step_anchor`；
5. 再次求解。

当前 SCP 更新锚点时，**不会在每个预测结点重新执行完整 LSE 聚合**。因此，“LSE + SCP” 不等价于逐结点重新构造完整软最小屏障函数；最近接触对在预测期间切换时，需要单独验证匹配结果。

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
同一名义参考窗口（NominalWindow）
同一 QP backend、容差和迭代上限
同一 max_rows、CBF stride、brake margin、external motion
同一 SCP iteration / stride
只改变 soft_min_temperature_m
```

每个窗口记录：

| 指标 | 用途 |
| --- | --- |
| 原始约束行数 / 聚合后约束行数 | 检查 LSE 是否减少了约束行 |
| 每组 $h_{min}$、$h_{lse}$ | 验证保守性 |
| $\tau\log K$ | 理论保守上界 |
| 权重、梯度夹角、$\|g_{lse}\|$ | 检查方向混合和抵消 |
| `opposing_rows` / `stalled` | 检查对向保护 |
| `max_slack` 和对应约束行 | 定位软安全约束的放宽量及其来源 |
| 线性化屏障值 / 真实最小距离 | 区分模型预测与几何查询结果 |
| 跨窗口加加速度变化、求解耗时、QP 状态 | 检查平滑效果和计算代价 |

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
5. 聚合后，每条输出约束对应的松弛变量由该接触对在整个预测时域内的软约束共享；
6. LSE 不修改松弛罚权重，只通过屏障值、梯度和约束数量间接影响松弛量。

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
