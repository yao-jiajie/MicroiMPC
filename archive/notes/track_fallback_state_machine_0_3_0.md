# 0.3.0 Track / Fallback 状态机（历史设计，已删除）

> 本文是归档记录，不描述现在的代码。0.4.0 的 PSF 重构删除了 `ExecutionState`、`ControlMode`、`StoppableBackup` 与偏差预算回退，运行时改为无状态预测安全滤波：CBF 行与四阶限幅盒是唯一的安全边界，参考缺失或过期时保持当前 command。现行设计见 `docs/psf.md`。
>
> 内容取自 `docs/trajectory_tracking_visual_guidance.md` 第 3、4、9、10 节与 `docs/nominal_trajectory_filter.md` 第 3、4 节（2026-09 合并文档时移出）。

---

## 1. 目标跟踪与受控不变性（Viability）分离

```text
  【SGR 范式 (0.2.0)】: 可停性作为主控制目标
      当前构型 q0 ──► 寻找时域内可停平衡点 q* ──► 目标函数强制 (v_N, a_N) -> 0

  【Track 范式 (0.3.0)】: 可停性作为外置受控不变集（安全后备约束）
      当前状态 x0 ──► 自由追踪名义参考序列 x_nom ──► 独立前向推演验证 x_N in S_viable
```

### 1.1 状态空间安全回退可行域

令系统状态向量为 $x = [q^\top, v^\top, a^\top]^\top \in \mathbb{R}^{3n}$。定义构型空间与运动学联合约束下的受控不变集 $\mathcal{X}_B(t)$：

$$\mathcal{X}_B(t) = \left\{ x \in \mathcal{X}_{\mathrm{box}} \;\middle|\; \exists w(\tau) \in \mathcal{W}_{\mathrm{box}}, \; \text{s.t. } \forall \tau \ge t, \; h(q(\tau)) \ge 0, \; \lim_{\tau \to \infty} (v(\tau), a(\tau)) = (0, 0) \right\}$$

即所有「从当前状态出发，存在至少一条 jerk 有界轨迹，全程不与障碍干涉且最终停稳」的状态。

| 控制模式 | 性能目标 | 必须满足的安全不变量 |
| :--- | :--- | :--- |
| `Regulate` | 向可停设定点 $q^\star$ 收敛 | 时域内满足盒约束与离散 CBF |
| `Track` | 最小化与名义轨迹的加权状态误差 | 执行首步后，预测末端位于受控不变集内：$x_N \in \mathcal{X}_B(t_N)$ |
| `FallbackBraking` | 脱离参考，执行已检验的刹车轨迹 | 制动轨迹全程满足限幅盒，无几何穿透 |

### 1.2 预测-提交-缓存协议

1. **前向联合验证**：接受第 $k$ 窗预测 jerk 序列前，`StoppableBackup` 以预测末端 $x_N$ 为初值调用 MIR 生成一段刹车轨迹，对连接段与刹车段联合做限幅与几何距离的离散抽样校验；
2. **安全状态缓存**：验证通过才提交首步 $w_0^*$，并把剩余已验证刹车轨迹存入后备缓存；
3. **确定性回退**：之后任一周期参考断流、求解超时或候选验证失败，立即沿缓存的刹车轨迹减速停稳。

## 2. 参考策略与执行状态正交

```text
               ┌───────────────────── ReferencePolicy ─────────────────────┐
               │   • kRegulate: 设定点相空间投影，末端强制归零             │
               │   • kPSF: 跟踪连续时间名义状态序列                        │
               └─────────────────────────────┬─────────────────────────────┘
                                             │ 正交组合
                                             ▼
┌────────────────────────────────────── ExecutionState ──────────────────────────────────────┐
│   [Following] ────────── 激活屏障行或接近边界 ──────────► [Deviating]                      │
│          ▲                                                     │                           │
│     恢复合法参考                                      松弛量超限 / 验证失败 / 求解不可行   │
│          │                                                     ▼                           │
│   [Held] ◄────────────── 刹车轨迹执行完毕 ─────────────── [FallbackBraking]                │
└────────────────────────────────────────────────────────────────────────────────────────────┘
```

进入 `FallbackBraking` 只是执行状态切换，`ReferencePolicy` 保持 `PSF`；上层重新提交合法参考后平滑重入 `Following`。`Deviating` 下的偏差只作诊断（`nominal_error_rad`），不触发回退。

另一版本的描述（`nominal_trajectory_filter.md`）把状态写成 `Nominal → Deviating → Fallback → Held`，含义相同。

## 3. 设计中的完整状态机

```text
Idle
  ├─ Regulate：静止目标调节
  └─ Track：移动参考跟踪

Track
  ├─ Nominal：正常跟踪
  ├─ Deviating：CBF 产生有限偏离
  ├─ Yielding：降低参考进度（未实现）
  └─ Fallback：切换到受限刹停

Fallback
  ├─ Braking：连续减速
  ├─ Held：安全保持
  └─ Rejoin：重新接续新参考轨迹
```

| 条件 | 动作 |
| --- | --- |
| CBF 未激活，偏离小 | `Nominal` |
| CBF 激活，指令偏离名义参考 | `Deviating` |
| 障碍接近但仍可安全减速 | `Yielding` |
| 松弛量超限、QP 不可行、参考轨迹失效 | `Fallback` |
| 参考轨迹过期或路径版本无法接续 | `Fallback` |
| 轨迹结束或收到停车请求 | 静止终端 / `Held` |
| 当前轨迹持续不可执行 | 保持有效回退并请求慢层更新；新参考验证通过后才 `Rejoin` |

## 4. 0.3.0 的分阶段计划

### 前置：输入准入与可停回退基础

先建立 `ReferenceValidator`、参考调节策略和独立 `StoppableBackup` 的约定，再开放 Track。验收包含：

- 在已验证的回退可行域内覆盖非零 v/a、临近关节限位及多接触制动；域外状态明确拒绝；
- NaN、过激目标、反向目标、导数不一致、过期参考和坏版本不会产生未经验证的发送；
- 新 QP 失败时能接续有效缓存；场景改变使缓存失效时能报告并进入既有停止流程；
- 候选连接段、制动尾段和最终填充均被验证；
- 缓存提交、发送失败和已发送前缀有一致的状态语义。

### 0.3.0-A：移动状态参考

把 `PositionMpc` 的静止位置参考扩展为 `q_ref[k], v_ref[k], a_ref[k], j_ref[k]`。验收：Track 不在每窗主动停车；空旷环境 command 接近参考；CBF 激活后偏离受控；Fallback 能从 command 边界连续执行；Regulate 行为不变。

### 0.3.0-B：MIR 参考适配器

`mirPlanStates / MIR tracking → NominalSource → ReferenceWindow → PositionMpc`，MIM 不在实时路径直接依赖 MIR 内部状态机。

### 0.3.0-C：参考版本和连续切换

trajectory sequence、source time 与 age，只保留最新一帧的参考窗口缓存，从 command 状态重新接续，参考过期与切换失败走 Fallback，偏差、进度与 rejoin 诊断。

## 5. 为什么删掉

- 有限采样的刹停推演只是工程验证，不构成终端不变性证明；它的存在让「偏离」「回退」这些执行状态看起来像安全论证，实际安全仍取决于 CBF 行和限幅盒；
- 每窗一次 MIR 刹停推演加联合几何校验，占用窗预算；
- 状态机让 PSF 与 Regulate 的边界模糊。无状态之后，参考只进代价，安全只在约束里，两件事分开。
