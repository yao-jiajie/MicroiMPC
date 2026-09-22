# 二次规划求解器架构比较：OSQP（一阶分裂法）与 Clarabel（内点法）

## 摘要

本文深入评估并将 [Clarabel](https://clarabel.org/stable/) 原对偶锥内点法求解器与 [OSQP](https://osqp.org/)（交替方向乘子法，ADMM）一阶算子分裂求解器进行学术与工程对照。**当前产品默认已切换为 Clarabel**（`solver_eps_abs = 1e-6`）；OSQP 保留为热启动对照后端。

在窗口模型预测控制（MPC）中，每个控制周期求解一个中等规模凸二次规划（标准 6 轴时域 $N=16$ 下包含 $96 + B$ 个决策变量与约 $500$ 行约束）。本文旨在回答：**在毫秒级实时执行、热启动重用与高精度动力学限幅条件下，从一阶分裂法转向二阶内点法在数学收敛性、确定性截断误差与计算延迟上的得失权衡。**

代码后端已通过 `QpBackend::kClarabel` 运行时选择，两个求解器始终编译进库；实测基准对照数据见 [experiments.md#qp-后端osqp-vs-clarabel2026-09-17](experiments.md#qp-后端osqp-vs-clarabel2026-09-17)。

---

## 1. 求解器数学原形与标准型映射

### 1.1 优化问题拓扑结构
两款求解器在处理二次规划时采用完全不同的代数标准型：

```text
  【OSQP 标准型（双边盒约束格式）】
  min_x  0.5 * x^T P x + q^T x
  s.t.   l <= A x <= u
  • 优势：动力学边界与两边限幅无需分裂变量，直接映射为投影算子。

  【Clarabel 标准型（对称齐次锥规划格式）】
  min_{x,s}  0.5 * x^T P x + q^T x
  s.t.       A_c x + s = b_c,   s in K
  • 约束转换：盒约束 l <= A x <= u 必须拆分为非负正交锥积：
      K = {0}^m_eq x R^m_ineq_+
      [ A ] x + s_1 = u   (s_1 >= 0)
      [-A ] x + s_2 = -l  (s_2 >= 0)
  • 结构代价：线性约束矩阵行数与松弛锥变量规模近似翻倍。
```

---

## 2. 算法机理横向对比：ADMM vs. 原对偶内点法（IPM）

| 比较维度 | OSQP (ADMM 算子分裂法) | Clarabel (原对偶内点法, IPM) | 对 MicroiMPC 的控制理论影响 |
| :--- | :--- | :--- | :--- |
| **理论收敛阶** | 一阶收敛（线性收敛），在中等精度收敛快，尾部收敛缓慢 | **二阶局部收敛（拟牛顿收敛）**，典型 10~25 次迭代达到 $10^{-8}$ | Clarabel 在高精度下具有严格确定性；OSQP 在固定迭代上限截断时具有随机残差漂移。 |
| **时序热启动能力<br>(Warm-Start)** | **天然支持原对偶状态热启动**：将上一窗位移与对偶乘子作为初值，迭代步数锐减 $60\% \sim 80\%$ | **理论不可行/极度受限**：内点法迭代点必须严格位于中心路径邻域内部，外部热启动破坏中心性测度 | 在平滑跟踪工况下，OSQP 凭借热启动通常 $<1.0\,\mathrm{ms}$；Clarabel 每次均为冷启动冷分解。 |
| **不可行检测机制<br>(Infeasibility Certificate)** | 仅依赖对偶残差发散比率；不可行时返回停留在可行域外部的模糊数值 | **具备自对偶嵌入（HSDE）不可行射线证书**：精确证伪约束冲突 | 配合硬 CBF 时，Clarabel 能以数学确定性报告无解；OSQP 则表现为最大迭代截断。 |
| **KKT 矩阵分解重用** | 仅依赖步长参数 $\rho$。结构不变时，KKT 矩阵分解可在初始化阶段**完全静态固化** | 每次牛顿迭代均涉及缩放矩阵（Scaling Matrix $W$）变化，**每步必须重新进行数值 LDL 分解** | Clarabel 单步计算开销显著高于 OSQP，对实时 CPU 吞吐量要求高。 |
| **求解器依赖与线程安全性** | 原生 `C`，内嵌静态 QDLDL；纯单线程无动态分配 | 原生 `Rust` 经 C-FFI 封装；内嵌正则化 QDLDL；无多线程依赖 | 两者均符合 `threads.md` 对实时路径严禁动态内存申请的硬规则。 |

---

## 3. 对本库当前 16 ms 窗口 MPC 的收益与损耗分析

### 3.1 核心理论收益
1. **彻底消除 ADMM 残差截断噪声与机械结构激励**：
   在高速大机动工况下，OSQP 在 200 次迭代截断时，残差约为 $10^{-3} \sim 10^{-4}$，导致输出的常加加速度 $w_0$ 发生轻微越界（实测 $|w/j_{\max}| = 1.07$），迫使系统执行出解后的非线性硬截断，引发高阶连续性破坏。Clarabel 凭借牛顿步直接收敛至 $10^{-8}$，**输出解天然严格落在物理限幅盒内，彻底消除出解截断引发的高频抖动**。
2. **免除对偶乘子缩放敏感性（Scaling Robustness）**：
   内点法对目标函数跟踪项（$10^2$）与松弛变量惩罚项（$10^6$）之间的病态跨数量级矩阵具备更好的数值鲁棒性，不再依赖脆弱的 Ruiz 等比矩阵预处理。

### 3.2 现实工程代价与瓶颈
1. **单周期计算耗时反超**：
   实测数据显示（[experiments.md#qp-后端osqp-vs-clarabel2026-09-17](experiments.md#qp-后端osqp-vs-clarabel2026-09-17)）：在无障碍平滑工况下，OSQP 凭借热启动平均耗时仅为 **$0.78\,\mathrm{ms}$**；而 Clarabel 每次均需进行完整冷分解，平均耗时为 **$1.85\,\mathrm{ms}$**，P99 峰值达 **$3.6\,\mathrm{ms}$**。
2. **盒约束行翻倍导致 KKT 规模扩展**：
   双边盒约束改写为非负锥使得约束矩阵维度翻倍，抵消了内点法迭代次数少的优势。

---

## 4. 架构集成结论

在 MicroiMPC 体系中：
- **默认后端为 Clarabel**（`solver_eps_abs = 1e-6`）：6d 双臂每窗两个 QP、每个约 7 ms，12d 单 QP 实测 mean 16.4 ms / p99 20.9 ms，后者已超出 16 ms 窗预算，上柜前需要重新评估；
- **OSQP 保留为热启动对照后端**（`QpBackend::kOsqp`，`solver_eps_abs` 的 `solver_eps_rel = 1e-4` 仍决定其实际停止点）：平稳跟踪时 CPU 占用更低；
- 两个后端共享完全一致的 `MPCSolver` 组装接口；eps 扫描见 `tools/benchmark_solver_eps.py`。

16×16（16 个预测点 × 16 ms 窗长）默认 `eps=1e-4`、200 迭代，未收敛率仍约 **4.1%**（[experiments.md](experiments.md) §16）。未收敛窗的残差由最后一次 ADMM 迭代决定，**不等于**配置的 `eps`。快速靠近限幅边界时，这一点被放大成窗间 jerk 抖动（[survey.md](survey.md) §8.1）。

内点法把同一道小 QP 收到 $10^{-8}$ 量级时：

- `solver_converged` 应接近恒真，未收敛不再是常态安全事件
- 容差不必再在「限幅范围内够细」和「200 步到得了」之间折中；1e-4 配方是为 ADMM 量的
- 1 ms QP 上 `eps=1e-4` 已比 jerk 的限幅范围粗 33 倍（[mpc_config.h](../include/microi_mpc/mpc/mpc_config.h) 注释）；内点法按限幅范围去设容差，不必靠截断混过去

[survey.md](survey.md) §8.2 把 Clarabel 和 ProxQP、QPALM 并列，指的就是这一条：小 QP 精确解，直接消截断随机性。

### 3.2 解完后不必再把 $|\tilde w|$ 限制回 1 以内

OSQP 在关 polish 或触上限时曾测到 $|w/j_{\max}|=1.07$（experiments §6）。decode 必须先把 jerk 块限制到 $[-1,1]$，再解析填充。这一步限制不可微，也是抖动源之一。

高精度可行解落在限幅范围内，这种越界限制会更少触发。安全层仍要保留这道限制：换了求解器，限幅范围仍是硬约束。

### 3.3 不再受 Ruiz 预留行缩放问题的影响

`solver_scaling=0` 是因为 OSQP 的均衡因子在 `setup` 时按**全零 CBF 槽**固定算好，随后写入的梯度不参与缩放，开 scaling 反而会破坏安全约束、变慢（experiments §8、§15b）。

Clarabel 每步分解当前 KKT，不依赖「在 `setup` 时固定不变的行尺度」。预留零行仍在，但不会以同一种方式污染整窗均衡。这条是「少一个 OSQP 特有陷阱」，不是新控制律。

### 3.4 病态 slack 权

$w_\xi=10^6$、$w_{\xi,1}=10^3$ 相对跟踪权 $10^2$，Hessian 条件数差几个数量级。ADMM 的 $\rho$ 要追这个尺度（本库还开了 `adaptive_rho`，追一次就重分解）。内点法用 NT 尺度 + 正则化 LDL，对这类「硬安全约束 + 软跟踪」通常比 ADMM 稳。未在本库矩阵上测过。

### 3.5 状态码语义对齐安全事件

`Solved` / `MaxIterations` / `MaxTime` / 不可行证书比 OSQP 的 `status_val` + 残差更好接入现有检查：未收敛、残差大、`max_slack` 被抬起。若未来去掉松弛量做硬 CBF，不可行证书能区分「无运动」和「算到一半」。

### 3.6 同结构热更新，可继续预留 CBF 行

关 presolve / chordal 之后，逐窗改 $P$（零空间 cost 开时）、$A$（CBF 梯度）、$q,b$ 与现在相同。不必每窗重新分析稀疏。论文称首次 LDL 之后可不再分配——与「预分配求解器工作区」的硬规则同向，**仍需在 C++ FFI 上核实无隐式分配**。

### 3.7 墙钟可交给求解器

`MaxTime` 可直接限制在 `segment_wall_budget_s` 内，现已接线：
`MpcConfig::clarabel_time_limit_s`（秒，0 = 不限制，映射到 `settings.time_limit`）。
超时返回失败，而不是像 OSQP 那样返回一个 capped 候选；OSQP 只有迭代上限，
时间是事后量的。这是工程便利，不是精度。

### 3.8 默认后端不引入线程池

自带 QDLDL、单线程牛顿步，和现在 builtin OSQP 一样不跟 MORA 抢核。前提是不要打开 faer / 多线程 BLAS。

## 4. 官方有、本库暂时用不上的能力

这些是 Clarabel 的真实优势，只是**当前用不上**。写在这里以免和 §3 混在一起。

| 能力 | 为何现在用不上 |
| --- | --- |
| SOCP | 没有 $\lVert v_{\mathrm{tcp}}\rVert_2\le v_{\max}$、力矩椭球、笛卡尔球。产品目标在关节；笛卡尔经 IK 后 `setGoal` |
| SDP / 弦分解 | 实时控制层（快层）不做 LMI（线性矩阵不等式）、不估计椭球不变集 |
| 指数锥 / 幂锥 | 没有相对熵、几何规划、风险度量进实时层 |
| 任意精度 / BigFloat | 实时 `double` |
| CVXPY 默认求解器 | 实时路径是 C++17，不经 Python 建模 |
| 比 ECOS 更快的 QP | 比较对象不是 OSQP；本库已经直接处理 $P$ |
| 商业测试集「整体更快」 | Maros–Mészáros / 锥库，不是 16×16 C12A 窗；**不能外推成实机（上机柜）更快** |

以后若把关节速度限幅收成 TCP 速率锥、或把协方差约束写进 QP，SOCP 才变成产品能力。那是改问题，不是换求解器的附赠。

## 5. 换成 Clarabel 不会自动得到的，以及代价

### 5.0 构建：已作为 thirdparty 进库

Clarabel.cpp（v0.11.1，含 Clarabel.rs 与 `cargo vendor` 的全部 crate）在仓库
`thirdparty/` 下；OSQP 仍走系统 / vcpkg 的 `find_package(osqp)`：

- Clarabel 是必编依赖，crate 源码已 vendored，不联网；
- Clarabel 是必编依赖（需要 rustc >= 1.70），Rust 侧只跑
  `cargo build --release --locked`，头文件已随树提供，不需要 cbindgen；
- Rust 依赖已经 `cargo vendor` 到
  `thirdparty/Clarabel.cpp/rust_wrapper/vendor/`（21 MB，48 个注册表 crate；
  Cargo.lock 共 50 个 package，含 `clarabel`/`clarabel_c` 两个 path 包），并用
  `rust_wrapper/.cargo/config.toml` 重定向 `crates-io`；已验证空
  `CARGO_HOME` + 断网可编译（rustc 1.75，MSRV 1.70）；
- pip 构建现在默认就带 Clarabel 后端（无需额外 `--config-settings`），
  `microi_mpc.QpBackend.CLARABEL` 可直接选择；
- 升级步骤见 `thirdparty/README.md`。

### 5.1 不是免费加速

16×16 已测 OSQP 均值 **3.3 ms**、峰值 **6.5 ms**，在 16 ms 预算内。内点法每次迭代分解 KKT，热启动弱。空窗（安全约束未激活、结构简单）时 ADMM 热启动（把上一窗口的解作为本窗口初值）往往代价更低。Clarabel 的优势场景是**靠近限幅边界 / 病态 / 要高精度**的窗，不是所有窗都更快。没在本库矩阵上测之前，不得把「论文更快」写成实机配方。

### 5.2 热启动是真风险

`solver_warm_start=true` 在本库是安全依赖：深穿案例上冷启动把目标误差从 10.8 mrad 增加到 **635 mrad**，间隙从 +13.0 mm 收缩到 +2.1 mm（`mpc_config.h`）。ADMM 把上一窗 iterate 当本窗初值几乎免费；内点法的中心路径初值差一个数量级，热启动研究有、工程默认弱。

若 Clarabel **冷启动也能在预算内 `Solved`**，这条风险消失。若不能，换求解器首先影响的是闭环表现，而不是先让跟踪变顺。替换前的检查必须包括：同一深穿用例、冷/热两种初值、峰值仍 $<16$ ms。

### 5.3 约束要改写成锥

$l\le Ax\le u$ 拆成 $Ax+s=b$、$s\in\mathcal{K}_{\ge 0}\times\{0\}\times\cdots$。盒式约束、等式、CBF 行各对应一块锥。`OsqpSolver` 不能 drop-in。装配、测试、残差口径都要重写。

### 5.4 一部分调参方式不再适用

`eps`、`rho`、`adaptive_rho`、`polish`、`scaling`、200 迭代上限是 ADMM 的参数。Clarabel 换成障碍参数、正则 $\epsilon$、KKT 容差、迭代/时间上限。16×16 扫参表（experiments §16）不能直接搬。`weight_jerk` 仍然要：它解决的是代价非唯一的问题，不是求解器截断。

### 5.5 FFI / 分配 / 构建

Rust 核心 + C++ wrapper（Clarabel.cpp）。要核：实时路径无堆分配、无隐式 rayon/BLAS 线程、CMake 可复现、wheel 可打包（与现在 bundle OSQP 同级）。Apache 2.0 不构成新的法务优势。

### 5.6 松弛仍在，安全论证不变

换求解器**不改变** CBF 线性化、用松弛量换取安全约束可行性、局部没有全局视野。[survey.md](survey.md) §7.4：learned 求解器不上实时路径是可验证性，Clarabel 仍是确定性凸求解器，这条拒绝不适用；但「精确解 ≠ 全局绕行」仍适用。

## 6. 和相邻选项的位置

| | 角色 | 对本库 |
| --- | --- | --- |
| OSQP（现状） | ADMM QP，热启动强，中等精度 | 已测、预算内；4% 未收敛 + 超出限幅后要再做限制 |
| **Clarabel** | 二次目标锥 IPM | 精确小 QP、锥扩展、C++ 可链；热启动弱 |
| PIQP（已接线） | 近端内点法，原生盒/区间约束 | `QpBackend::kPiqp`；12d mean 11.0 / p99 14.8 ms（Clarabel 16.4 / 20.9），6d 每 QP 4.2 ms（Clarabel 7.1-8.0） |
| ProxQP | 增广拉格朗日，机器人向 | 同样瞄准精确小 QP，热启动表现可能更接近现状 |
| QPALM | 增广拉格朗日 | 高精度 QP，无锥 |
| PIQP | proximal IPM，纯 QP | 病态 QP 测试集最硬之一；无 SOCP |
| HPIPM | 结构 Riccati IPM | 标准线性时变 MPC（模型预测控制）；本库是常 jerk 窗，利用不上这种结构 |
| SQP / IPOPT | NLP 外环 | 动力学已是线性常 jerk，套了等于多解同一个 QP |
| Gurobi / MOSEK | 商业 IPM | 离线对照可以，实时路径的许可与内存分配不合适 |

若目标只是「把现在这道盒式约束 QP 解准」，ProxQP / PIQP / Clarabel 都在候选名单，Clarabel 的差异化是**同一套代码以后能加锥**。若永远不打算写 SOCP，差异化变薄，应依据实测精度和热启动表现来选。

## 7. 若要换，最小工程面

1. 把 $l\le Ax\le u$ 编成锥：非负锥（盒式约束与 CBF 不等式）、零锥（若有等式）。
2. 新 `ClarabelSolver`（或求解器接口）实现 `setup` / `update` / `updateMatrixValues` / `solve`；`presolve=false`。
3. 默认 QDLDL、单线程；时间上限对准窗预算。
4. 重测：park→load、深穿、16×16 扫参表全部指标（slack、未收敛、jerk 跳、均值/峰值 ms）、冷启动深穿不得回归 635 mrad。
5. `weight_jerk` 与 slack 权另扫，不能沿用 ADMM 的 eps 故事。
6. 文档：`threads.md` 实时路径图、`tuning.md` 参数表、`technical.md` 依赖行。

未做上述对照之前，不把 Clarabel 写进默认配方。

## 8. 一句话

Clarabel 的完整优势是：**原生二次目标的锥内点法**（QP 只是其中一类）+ **高精度与不可行证书** + **结构不变的数据更新** + **Apache / C++ / 自带 QDLDL**。落到本库，能当真的只有「小凸 QP 解准，从而削弱 ADMM 截断、超出限幅后的再限制、预留行缩放」这三件事；锥、任意精度、弦分解、CVXPY 生态是储备能力。它替代不了 SQP，也还没有实机测时证明它比现在的 3.3 ms OSQP 更快。
