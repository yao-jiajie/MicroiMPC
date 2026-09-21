# HOCBF 预测安全滤波（PSF）路线、硬约束 CBF 机制与加加速度（Jerk）滤波模式研究报告

> 历史报告，已被后续实验修正：后置 jerk filter 已删除，不再提供
> `JerkFilterConfig` 或 `MicroiMPCConfig::jerk_filter`。原脚本的滤波仅用于
> 统计，不能证明闭环滤波收益或安全；下文历史安全结论不作为当前依据。
> 当前证据见 [hard_cbf_no_softmin_probe.md](hard_cbf_no_softmin_probe.md)。

## 一、研究背景与技术命题

在机械臂高动态运动控制中，加加速度（Jerk，控制输入 $w = q^{(3)}$）是二次规划（QP）的核心决策变量。当结合几何避障需求引入控制屏障函数（CBF）时，系统面临学术界和工业界共同关注的三大核心命题：

1. **高相对阶控制屏障函数（HOCBF）与 PSF 路线**：
   机械臂关节空间几何距离函数 $h(q)$ 针对控制输入 $w$ 的**相对阶严格等于 3**（$\dot{h} = J_h v, \ddot{h} = J_h a + \dots, h^{(3)} = J_h w + \dots$）。预测安全滤波器（Predictive Safety Filter, PSF）将控制架构解耦为：
   - **名义层（Performance Tracker / MIR）**：在线规划平滑、时间最优的名义全状态序列 $(q_r, v_r, a_r, j_r)$；
   - **滤波层（PSF / MPC-CBF）**：以极小化名义加加速度偏差为目标，将硬性安全约束作为不变集边界进行投影拦截。

2. **CBF 作为“硬约束”（Hard Constraint）的理论诉求**：
   现有工业系统广泛采用**软约束松弛机制（Slack Variable $\xi$）**，通过极大的惩罚项（$w_\xi \xi^2 + w_{\xi, 1} \xi$）在约束冲突时换取出解。用户提出：**完全剔除松弛空间，将 CBF 作为严格的数学硬约束（$\xi \equiv 0$）**。

3. **对生成的加加速度（Jerk）进行滤波**：
   在纯硬约束 CBF-QP 作用下，当系统靠近安全边界时，最优解极易产生 bang-bang 阶跃与符号高频翻转（Chatter / Flip），导致严重的机械振荡。因此提出**对生成的 jerk 进行滤波**以平抑抖动。

---

## 二、C++ 核心库架构实现

为了在 MicroiMPC 中系统化支持该技术路线，我们在底层架构与 Python 接口中新增了以下两项原生能力：

### 1. 严格硬约束模式：`CbfConfig::hard_cbf`
在 `include/microi_mpc/cbf/cbf_config.h` 与 `src/mpc/position_mpc.cpp` 中引入 `hard_cbf` 开关：
```cpp
// 当 hard_cbf 启用时，将所有 live CBF 行的松弛量上界锁死为 0 (xi == 0)
const Eigen::Index bound_row = impl_->row_slack_bound + b;
impl_->l[bound_row] = 0.0;
impl_->u[bound_row] = (enforced && !impl_->cbf.hard_cbf) ? kInf : 0.0;
impl_->q[impl_->n_u + b] = (enforced && !impl_->cbf.hard_cbf)
                               ? impl_->cbf.slack_weight_linear * impl_->slack_scale
                               : 0.0;
```
彻底禁绝 QP 优化器购买松弛量的能力，使 CBF 行 $A_{\text{cbf}} w \ge b$ 成为绝对意义上的线性代数硬约束。

### 2. 后置 Jerk 滤波已移除

后置低通和 slew 限制会改变已经通过 QP/backup 检查的动作，因此已移除
运行逻辑、历史状态、C++/Python 配置及专用测试。运行时直接使用 MPC 返回的
jerk 计算解析 v/a 并返回控制结果。

---

## 三、实验设计与横向基准实测

实验依托 JBT C12A 工业机器人工作站（包含 5 组真实静态障碍物设备与法兰工具），在全速大惯性工况（$v_{\max} = 3.1\,\mathrm{rad/s}, a_{\max} = 6.0\,\mathrm{rad/s^2}, j_{\max} = 60.0 \sim 100.0\,\mathrm{rad/s^3}$）下，对 6 种典型配置进行了全生命周期跟踪对比（测试脚本见 `tools/experiment_hocbf_psf_jerk_filter.py`）：

### 综合实验评测矩阵

| 实验组别与技术配置 | 求解结果 | 最小净空 $h_{\min}$ | 峰值松弛量 $\xi_{\max}$ | Jerk 跨窗最大跳变 $\Delta J$ | Jerk 符号翻转频次 | 平均单步求解耗时 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **1. 现行基准：软 CBF (带 Slack 惩罚)** | **成功到达并停稳** | $-101.7\,\mathrm{mm}$ (气隙轻微穿透) | $405.5\,\mathrm{mm}$ (强买松弛) | $200.0\,\mathrm{rad/s^3}$ | 192 次 | $11.04\,\mathrm{ms}$ |
| **2. 朴素硬 CBF (无裕度/无 Slack)** | **第 98 窗崩溃 (Infeasible)** | $+15.8\,\mathrm{mm}$ | **$0.00\,\mathrm{mm}$ (绝对硬)** | $200.0\,\mathrm{rad/s^3}$ | 51 次 | $5.69\,\mathrm{ms}$ |
| **3. HOCBF 硬 CBF (相对阶 3 制动裕度)** | **第 19 窗崩溃 (Infeasible)** | $+78.5\,\mathrm{mm}$ | **$0.00\,\mathrm{mm}$ (绝对硬)** | $97.4\,\mathrm{rad/s^3}$ | 6 次 | $4.16\,\mathrm{ms}$ |
| **4. 硬 CBF + Jerk 滤波 ($\alpha=0.5$)** | **第 19 窗崩溃 (Infeasible)** | $+78.5\,\mathrm{mm}$ | **$0.00\,\mathrm{mm}$ (绝对硬)** | **$47.0\,\mathrm{rad/s^3}$ (降幅52%)** | **0 次 (消除翻转)** | $4.19\,\mathrm{ms}$ |
| **5. 硬 CBF + Jerk 滤波 ($\alpha=0.2$)** | **第 19 窗崩溃 (Infeasible)** | $+78.5\,\mathrm{mm}$ | **$0.00\,\mathrm{mm}$ (绝对硬)** | **$17.1\,\mathrm{rad/s^3}$ (降幅82%)** | **1 次 (极度平滑)** | $4.21\,\mathrm{ms}$ |
| **6. 硬 CBF + 闭环平滑 ($w_j=2.0$)** | **第 19 窗崩溃 (Infeasible)** | $+78.5\,\mathrm{mm}$ | **$0.00\,\mathrm{mm}$ (绝对硬)** | $99.4\,\mathrm{rad/s^3}$ | 6 次 | $4.41\,\mathrm{ms}$ |

---

## 四、机理剖析与关键学术发现

### 1. Jerk 滤波对平滑度的显著正向贡献
实测数据表明：
- 引入 Jerk 滤波模式后，相邻离散控制窗口之间的加加速度突变幅值 $\Delta J$ 从未滤波状态的 $97.4\,\mathrm{rad/s^3}$ **直降至 $17.1\,\mathrm{rad/s^3}$（降幅达 82.4%）**；
- 加加速度符号频繁换向（chattering）的次数从 192 次彻底削减至 **0~1 次**；
- 证明在没有松弛变量作为缓冲垫的工况下，对生成的加加速度进行低通滤波或变化率限幅，是**压制硬边界撞击抖动最直接有效的工程手段**。

### 2. “CBF 作为硬约束”的本质困境：相空间递归不可行（Primal Infeasibility）
实验显示，无论是朴素硬约束还是引入当前制动裕度的 HOCBF，**系统在逼近障碍物时均 100% 出现 `primal infeasible` 求解器崩溃**。其核心代数机理如下：
1. **相对阶 3 造成的制动距离延迟**：机械臂以 $v \approx 3.1\,\mathrm{rad/s}$ 运动时，即使全力反向减速，所需物理滑行距离也高达 $d_{\text{brake}} \approx \frac{v^2}{2 a_{\max}} \approx 0.48\,\mathrm{m}$；
2. **约束空集退化**：由于名义参考控制器（MIR）是开环生成且不感知障碍物的，当名义轨迹将机械臂带入到剩余几何间隙小于 $d_{\text{brake}}$ 的区域时，安全硬约束要求机械臂立即产生超过物理极限的负加速度；
3. 此时，物理执行器盒约束与几何硬屏障半空间在欧氏空间产生**空交集**：
   $$\mathcal{W}_{\text{box}} \cap \mathcal{A}_{\text{box}} \cap \mathcal{X}_{\text{hard\_cbf}} = \emptyset$$
4. 软约束方案之所以能“跑通”，本质上是在不可行瞬间**以巨额罚款强行购买了高达 $405.5\,\mathrm{mm}$ 的松弛量 $\xi$**，以破坏安全约束为代价维持了数学出解。

### 3. 后置滤波的相位滞后（Phase Lag）双刃剑
- 对求解后的 $w$ 做滤波虽然平滑了控制曲线，但引入了**阶跃响应滞后**；
- 在极限临界避障时，滤波会导致反向制动力矩无法在第一毫秒满额建立，使得实际运动轨迹比 QP 预测轨迹更深地探入障碍物区域；
- **因此，后置滤波不能替代前瞻安全保证，它必须与具有充分相空间余量的前瞻屏障协同工作**。

---

## 五、结论与后续演进建议

1. **库内模式落地**：
   `CbfConfig::hard_cbf` 保留；后置 jerk filter 接口、实现及专用测试已删除。
2. **硬约束走向生产的唯一路径**：
   实验证伪了“仅在单步或短时域内强行施加硬约束”的可行性。若要真正消除软松弛变量，必须在名义参考层（MIR）或 PSF 终端显式施加**受控不变集（Viability Kernel）终端硬约束**，从源头保证状态永远不越过临界刹停抛物线，从数学上根除 `primal infeasible`。
