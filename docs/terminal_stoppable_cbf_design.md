# CBF Rows：统一结点选择、独立裕度与 Slack

状态：本分支已实现统一结点选择配置、Safety/Decay 独立行规则和每接触共享 slack。可停条件仍是冻结法向与加速度盒下的工程近似，不是 jerk 受限机械臂的可停不变集证书。

## 1. 一个位置参数：`KnotSelection`

```cpp
enum class KnotSelection
{
    kNone,   // 无
    kFirst,  // 只选首个预测结点 k=1
    kAfterFirst, // 只选 k>1 的后续结点
    kAll     // 该行族候选集合中的全部结点
};
```

Python 对应 `mim.KnotSelection.NONE / FIRST / AFTER_FIRST / ALL`。所有“作用在哪些结点”的配置都使用这一个类型：

| 字段 | 作用 | `ALL` 范围 |
| --- | --- | --- |
| `safety.knots` | 生成 Safety 行的位置 | `constrained_steps / constrained_step_stride` 选出的结点 |
| `safety.hard_knots` | 不连接 Safety slack 的位置 | 同上 |
| `safety.stoppable_knots` | 在 Safety 行中加入速度相关可停条件的位置 | 同上 |
| `decay.knots` | 生成 Decay 行的位置 | 每个预测结点 `1..N` |
| `decay.hard_knots` | 不连接 Decay slack 的位置 | 同上 |
| `safety.margin.brake_margin_knots` | 应用制动裕度的 Safety 结点 | Safety 候选集合 |
| `decay.margin.brake_margin_knots` | 应用制动裕度的 Decay 行 | Decay 候选集合 |

`hard_knots` 和 `stoppable_knots` 必须是所属活动结点的子集。N=1 时首步和末端是同一结点；N>1 且 `hard_knots=FIRST` 时末端允许 slack。

`AFTER_FIRST` 在 N=1 时选择空集合；不会将末端重新解释为“后续步”。Margin 的位置是独立掩码，实际只作用于已启用的行，允许活动行为 FIRST 而 margin=ALL。硬度和可停子选择仍严格校验包含关系。

## 2. 配置结构

```cpp
struct RowSlackConfig
{
    double weight_quadratic = 1.0e6;
    double weight_linear = 1.0e3;
};

struct RowMarginConfig
{
    KnotSelection brake_margin_knots = KnotSelection::kAll;
};

struct SafetyMarginConfig : RowMarginConfig
{
    SafetyMarginConfig() { brake_margin_knots = KnotSelection::kAfterFirst; }
    double epsilon_m = 0.0;
    double growth_per_step_m = 0.0005;
};

struct SafetyRowsConfig
{
    KnotSelection knots = KnotSelection::kAll;
    KnotSelection hard_knots = KnotSelection::kFirst;
    KnotSelection stoppable_knots = KnotSelection::kNone;
    SafetyMarginConfig margin;
};

struct DecayRowsConfig
{
    KnotSelection knots = KnotSelection::kFirst;
    KnotSelection hard_knots = KnotSelection::kNone;
    double gamma = 0.05;
    RowMarginConfig margin;
};

struct CbfConfig
{
    bool enabled = false;
    SafetyRowsConfig safety;
    DecayRowsConfig decay;
    RowSlackConfig slack;  // 每个接触对的所有软行共用一份罚权重
    // 公共设置：接触容量、SCP、soft-min、外生运动、数值缩放等。
};
```

`knots=NONE` 就是关闭该类行。`CbfConfig.enabled` 仍是 CBF 总开关。Safety 与 Decay 各自选择硬度，但同一接触对的软行共用一个 slack；Safety 全硬不会锁硬软 Decay。

仓库默认结点配方（库 API 与 `realtime.py` 对齐）：Safety ALL、hard FIRST、stoppable NONE、brake margin AFTER_FIRST；Decay FIRST、hard NONE、brake margin ALL。Safety 首步使用原始间隙并且不允许 slack，后续 Safety 与首步软 Decay 使用公共制动裕度。CBF 总开关默认仍关闭，调用方显式启用。此处对齐的是七项结点配置，不改变示例的 gamma、接触容量、stride 或 QP 权重。

## 3. Safety 与 Decay 的职责

**Safety** 判断预测位置是否满足障碍净空；`stoppable_knots` 只属于 Safety，表示哪些结点额外绑定速度相关制动条件。

**Decay** 限制 barrier 下降速度；`decay.knots=FIRST` 只生成首步，`decay.knots=ALL` 生成每个预测结点的相邻衰减行。它不等同于 jerk 平滑惩罚，也不自动继承 Safety 的 margin 或硬度。

两类行都使用统一的 `ConstraintRowInfo` 记录行族、接触、knot、slack 列和缩放；不为每个接触/knot 分配堆对象。QP 构造时预留固定槽位，周期内只更新系数和边界。

## 4. Margin 与 Stoppable

几何查询输出已经扣过安全气隙：

$$h(q)=d(q)-d_{safe}.$$

Safety 的几何误差项为：

$$\epsilon_k=\epsilon+k\,\delta.$$

Safety 和 Decay 可以独立选择是否使用当前 command 状态得到的初始制动裕度。Delay margin 已删除，`brake_delay_s` 不再是新接口的一部分。

制动裕度公式只在 `CbfConstraintBuilder::brakeAwareMargin` 中实现。每个接触锚点计算一次，保留原始与扣过制动距离的两套一致数据；SafetyRows / DecayRows 通过各自的 `brakeMarginAt(k)` 选择使用哪套。两类同时使用时不会将制动距离扣两次。SCP 重锚仍调用同一个计算入口，并使用当前 command 速度投影到新的梯度；不分别在两类行中重算制动距离。这里共享的是制动规则及锚点数据，不是跨不同几何锚点固定一个距离值。

未选 stoppable 的 Safety 行约束：

$$\widehat h_k+\xi_{s,b}\ge\epsilon_k+M_{s,0}.$$

选中 stoppable 的行增加该结点状态相关的制动包络：

$$\widehat h_k+\xi_{s,b}\ge\epsilon_k+M_{s,0}+D(c_k),
\qquad c_k=\max(0,-g^\top v_k-b).$$

当前实现用冻结梯度和关节加速度盒的工程近似，并在当前状态及 jerk 盒限制的可达速度区间构造保守线性上界，使速度响应进入 QP 系数。它不是完整 jerk 停止证明；实际可停性需要进一步对原始状态与解析轨迹验收。

设未施加未来 jerk 时的有符号闭合速度为 `c_free=-gᵀ(v0+kT*a0)-b`，恒 jerk 盒允许的速度变化半径为：

$$R_k=\frac{(kT)^2}{2}\sum_j|g_j|j_{max,j}.$$

关节速度盒同时给出上限 `C=sum(|g_j|*v_max,j)+max(0,-b)`。正闭合速度区间取：

$$U_k=\min(C,\max(0,c_{free}+R_k)),\quad
L_k=\min(U_k,\max(0,c_{free}-R_k)).$$

具体弦线上界为：

$$A=\sum_j|g_j|a_{max,j},\quad
\alpha_k=(L_k+U_k)/(2A),\quad\beta_k=-L_kU_k/(2A).$$

在可达正闭合速度区间 `[L_k,U_k]` 内，`c²/(2A) <= alpha_k*c+beta_k`。代码同时保留几何行和速度行：

$$\widehat h_k+\xi_{s,b}\ge\epsilon_k+M_{s,0},$$
$$\widehat h_k+\alpha_k(g^\top v_k+b)+\xi_{s,b}\ge\epsilon_k+M_{s,0}+\beta_k.$$

二者共同处理接近和远离方向，使用相同 Safety slack 和 hard 选择。弦线上界会比二次距离保守；初次全速度盒上界在场景中曾导致硬行不可行，因此改用结点可达区间。它避免了旧泰勒切线低估距离的问题，但 jerk 盒在这里仅界定结点速度范围，并未补全 jerk 受限制动距离或法向变化。起点裕度与此包络同时开启时会显式叠加，可能重复预留空间。

Decay 对选定间隙余量施加：

$$B_k+\xi_{d,b}\ge(1-\gamma)B_{k-1}.$$

Decay 的 `margin.brake_margin_knots` 决定哪些衰减行使用制动裕度；它不读取 Safety 的 epsilon/growth。裕度按本窗起点 command 状态计算。对以 k 结束的每一条衰减行，选中时在该行的两端使用同一个裕度，不将“是否选中 k-1”再次代入，因此不会人为制造首步/后续之间的裕度跳变。

## 5. 典型配置

### 所有 Safety 结点可停，首步 Safety 硬，Decay 首步软

```python
cfg.cbf.enabled = True
cfg.cbf.safety.knots = mim.KnotSelection.ALL
cfg.cbf.safety.hard_knots = mim.KnotSelection.FIRST
cfg.cbf.safety.stoppable_knots = mim.KnotSelection.ALL
cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.NONE

cfg.cbf.decay.knots = mim.KnotSelection.FIRST
cfg.cbf.decay.hard_knots = mim.KnotSelection.NONE
cfg.cbf.decay.margin.brake_margin_knots = mim.KnotSelection.NONE
```

### 仅首步可停，Decay 全时域软

```python
cfg.cbf.safety.stoppable_knots = mim.KnotSelection.FIRST
cfg.cbf.decay.knots = mim.KnotSelection.ALL
cfg.cbf.decay.hard_knots = mim.KnotSelection.NONE
```

### 关闭某一类行

```python
cfg.cbf.safety.knots = mim.KnotSelection.NONE
cfg.cbf.safety.hard_knots = mim.KnotSelection.NONE
cfg.cbf.safety.stoppable_knots = mim.KnotSelection.NONE

cfg.cbf.decay.knots = mim.KnotSelection.NONE
cfg.cbf.decay.hard_knots = mim.KnotSelection.NONE
```

### 表达旧版首步几何硬、后续步制动裕度的配方

```python
cfg.cbf.safety.knots = mim.KnotSelection.ALL
cfg.cbf.safety.hard_knots = mim.KnotSelection.FIRST
cfg.cbf.safety.stoppable_knots = mim.KnotSelection.NONE
cfg.cbf.safety.margin.brake_margin_knots = mim.KnotSelection.AFTER_FIRST
cfg.cbf.decay.knots = mim.KnotSelection.FIRST
cfg.cbf.decay.hard_knots = mim.KnotSelection.NONE
cfg.cbf.decay.margin.brake_margin_knots = mim.KnotSelection.ALL
```

这能在新接口里表达旧 STEP1 的结点、硬度和 margin 位置语义，并恢复旧版每接触共享 slack 的代价语义。仍不承诺数值后端或其他配置改变后逐位一致的闭环轨迹。

Safety 的 `ALL` 仍受 `constrained_step_stride` 影响。例如 N=16、stride=4 是 `{1,5,9,13,16}`；Decay 的 `ALL` 是 `1..16`。两者都不自动覆盖结点之间的 1 ms 轨迹。

## 6. 行抽象与共享 Slack

目标接口位于 `include/microi_mpc/cbf/constraint_rows.h`：

```cpp
enum class RowKind { kSafety, kDecay };

struct ConstraintRowInfo
{
    RowKind kind;
    int contact;
    int knot;
    int slack_column;  // -1 表示硬行
    double scale;
};

class ConstraintRows
{
public:
    virtual ~ConstraintRows() = default;
    virtual bool activeAt(int knot) const noexcept = 0;
    virtual bool hardAt(int knot) const noexcept = 0;
};
```

`SafetyRows` 额外实现 `stoppableAt(knot)`；`DecayRows` 只实现自己的 active/hard 规则。求解器用元数据完成：

- 行系数与上下界更新；
- jerk 投影后的 slack 修复；
- 硬行残差验收；
- 共享 slack 的 `max_slack` 诊断。

每个接触对预留一个非负 `xi_b`，Safety、其 stoppable 附加行以及 Decay 的软行连接同一列；硬行不连接 slack 列。只要任一行族在该接触上有启用的软行，共享变量就允许非负取值；没有任何软行或接触未激活时才锁零。不能仅因 Safety 全硬就锁死该变量，否则会把软 Decay 意外变硬。

公共罚项只计一次：`J_slack = weight_quadratic * xi_b² + weight_linear * xi_b`，通过 `cfg.cbf.slack` 配置。固定轨迹下，`xi_b` 覆盖各软行所需放松量的最大值；不会因同时放松两类行而支付两份费用。共享 slack 不能分别归因到 Safety 与 Decay，因此删除原分项 slack 输出，保留 `max_slack`。硬行残差仍按行元数据分别验收。

变量数恢复为 `dof * horizon + max_rows`，而非 `dof * horizon + 2 * max_rows`；每接触也只保留一条 slack 非负边界。6 轴、N=16、128 接触容量时为 224 个变量。Safety/Decay/stoppable 行槽位本身不因共享 slack 改变，QP 行总数不保证与更早的未重构版本一致。

```python
cfg.cbf.slack.weight_quadratic = 1e6
cfg.cbf.slack.weight_linear = 1e3
```

## 7. 兼容入口与迁移

当前代码暂保留旧平铺字段，配置时归一化到新结构，便于已有工具逐步迁移。新代码应使用嵌套配置，不要混用两套入口：

| 旧入口 | 新入口 |
| --- | --- |
| `enable_safety_rows=false` | `safety.knots=NONE` |
| `enable_decay_rows=false` | `decay.knots=NONE` |
| `decay_full_horizon=true` | `decay.knots=ALL` |
| `enable_stoppable_rows=true` | `safety.stoppable_knots=ALL` |
| `STEP1_EXACT_HARD` | `safety.hard_knots=FIRST`，启用制动裕度时 `safety.margin.brake_margin_knots=AFTER_FIRST` |
| `FULL_HORIZON_HARD` | 两类各自将 `hard_knots` 设为其 `knots` |
| `slack_weight_*` | `cbf.slack.weight_*` |

Delay 字段已从 C++、Python 及工具调用中移除，旧的非零 delay 参数不再接受。

## 8. 实施与验证

本分支已经完成：

- `KnotSelection`、Safety/Decay 嵌套配置和配置子集校验；
- Safety/Decay 行抽象、独立硬度选择和每接触共享 slack 槽位；
- Python 绑定与 stubs；
- N=1/N=4、四种结点选择、Safety/Decay 活动与 margin 位置组合、三个 QP 后端、共享罚权重和硬软组合测试；捕获 QP 核对变量数与共享 slack 列。

仍需继续验证：

- 多接触、SCP、soft-min 和外生运动组合；
- 全时域 Decay 的求解预算与可行域收缩；
- Stoppable 线性上界在实际 command 速度和 1 ms 解析轨迹上的误差；
- 历史实验里带 delay 的旧数字不能当作新版测量结果。

即使 `stoppable_knots=ALL`，也不能宣称整个机器人处于严格可停不变集；它只约束被选中的 QP knots，且依赖冻结法向和局部制动上界。失败仍沿现有 prepare/commit 回滚与二类停止路径处理。
