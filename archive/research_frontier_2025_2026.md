# 2025–2026 前沿论文摘要调研

本文整理与 MicroiMPC 直接相关的近期研究，重点回答三件事：论文解决什么问题、大致采用什么方法、哪些部分值得本库借鉴。资料核对日期为 **2026-09-03**；未正式发表的工作按 arXiv 预印本看待，论文中的性能和安全结论仍需在 C12A、MORA 凸块环境与 1 ms command 位置流上独立复现。

MicroiMPC 当前是关节空间的 SCM（可停目标镇定 + 窗口 jerk MPC + CBF）。它已经能在障碍前连续减速和停车，但不会换边绕行；动态环境只支持预注册固定形状障碍的位姿更新；安全余量主要来自固定距离、障碍速度和制动延迟；QP 还同时承担运动生成与安全过滤。现状和路线分别见 [roadmap.md](../docs/roadmap.md) 与 [survey.md](../docs/survey.md)。

## 1. 结论摘要

| 优先级 | 研究方向 | 对本库的价值 | 建议 |
| --- | --- | --- | --- |
| P0 | 预测安全滤波 + backup 终端集 | 把现有可停策略提升为递归可行的安全证书 | 近期原型 |
| P0 | 鲁棒 CBF + 在线误差界 | 将 command–servo 误差变成自适应安全余量 | 近期实现 |
| P1 | 全局/局部两层规划 | 解决 SCM 只能停、不能换边的问题 | 独立规划线程实现 |
| P1 | 视觉 CBF | 从“避碰”扩展到“目标持续可见” | IK 入口之后实现 |
| P1 | 名义策略/轨迹 + 外置安全盾 | MIR 负责顺滑运动，SCM 只修正危险部分 | 中期重构 |
| P2 | 高相对阶 CBF | 减少制动裕度的保守性 | 研究验证，不直接替换现控制器 |
| P2 | Poisson / 3DGS 连续场 | 减少几何梯度切换并直接消费感知表示 | 与当前凸块合同冲突，保持观察 |
| P3 | 生成策略内置安全 | 面向 VLA/生成式策略的安全推理 | 只借鉴接口思想，不承担最终安全责任 |

总体判断：近期论文没有推翻本库“短时域预测控制 + CBF + 可停 backup”的快层形态。最值得借鉴的是 **显式终端安全集、在线不确定性余量、外置安全盾和视觉约束**。换边仍应由异步规划层完成，而不是把快层预测时域拉长。

## 2. 预测安全滤波与外置安全盾

### 2.1 Safety-Aware Performance Boosting for Constrained Nonlinear Systems

- **论文**：[arXiv:2603.19361](https://arxiv.org/abs/2603.19361)，Saccani 等，2026。
- **摘要**：论文研究受约束非线性系统中性能控制器与预测安全滤波器（PSF）的组合。传统 PSF 使用固定 Lyapunov 下降率，可能阻止暂时绕行等复杂动作；作者允许性能控制器同时提出名义输入和调度下降率，在继承 PSF 安全性的同时扩大可实现的安全稳定轨迹集合。实验对象是带移动障碍的倒立摆，而不是机械臂。
- **大致方法**：先用一个预稳定的 PSF 保证状态、输入约束和闭环稳定，再把性能增强控制器参数化为因果算子。该控制器不能绕过 PSF，而是通过名义输入和有约束的调度信号影响安全优化。
- **可借鉴点**：MicroiMPC 的 jerk-aware 可停策略可以视为 backup controller。应把“预测末端可安全刹停”写成显式终端条件，并允许上层规划器给出绕行名义轨迹；SCM 只接受通过终端安全检查的首窗。
- **边界**：论文证明依赖其预稳定结构，不能仅凭“有一个停车函数”就宣称本库已满足同等结论。

### 2.2 VLSA: Vision-Language-Action Models with Plug-and-Play Safety Constraint Layer

- **论文**：[arXiv:2512.11891](https://arxiv.org/abs/2512.11891)，Hu 等，2025；IROS 2026。
- **摘要**：论文提出 AEGIS，在既有 VLA 模型输出端增加即插即用的 CBF 安全约束层，并发布 SafeLIBERO 基准。作者报告障碍规避率提升超过 50%，任务成功率提升接近 10%。
- **大致方法**：VLA 仍负责产生任务动作，外部安全层根据碰撞约束最小修改动作。安全模块与策略权重解耦，因此可以包裹不同 VLA 模型。
- **可借鉴点**：将 `setGoal`、未来的规划器或 VLA 都定义为“不可信名义命令源”，SCM 保持独立、可验证且不可绕过。公开 API 应区分 nominal goal、filtered command 和 safety diagnostics。
- **边界**：其动作层、机器人模型和 MicroiMPC 的 jerk 受限 1 ms 位置流不同；它支持的是架构定位，不是可直接移植的 CBF 行。

### 2.3 ProbeAct: Probe-Guided Training-Free Failure Recovery in Vision-Language-Action Models

- **论文**：[arXiv:2606.09740](https://arxiv.org/abs/2606.09740)，Zhang 等，2026，预印本。
- **摘要**：论文在不重训 VLA 的前提下检测抓取、搬运和放置失败，并对失败进行运行时恢复。作者报告 OpenVLA-OFT 在 LIBERO-plus 上的成功率由 69.6% 提升到 74.1%。
- **大致方法**：用轻量 probe 从 VLA 隐状态估计物体位置，以运动学状态机判断任务阶段和失败，再把重复失败位置编码成软安全集，由分层 CBF 最小修正后续动作。
- **可借鉴点**：本库已有 `stalled`、`opposing_rows`、slack 和未收敛诊断，可将它们提升为规划层事件，而不是只写日志。规划层可记录失败区域和失败侧别，避免反复提交同一条被 SCM 挡住的路径。
- **边界**：失败位置不等于物理危险集；不能把“以前失败过”直接混入硬碰撞 CBF，应作为规划代价或软约束。

### 2.4 Safe Vision Language Action Models via Barrier Enhanced Flow Matching

- **论文**：[arXiv:2607.29569](https://arxiv.org/abs/2607.29569)，Sinaei 等，2026，预印本。
- **摘要**：论文不是在生成完成后过滤动作，而是在 Flow Matching 去噪过程中加入平滑聚合屏障，使整个 action chunk 倾向于安全，并讨论生成分布与目标分布之间的 Wasserstein 距离界。
- **大致方法**：用 log-sum-exp 聚合多个时刻的屏障，在生成推理迭代中修正向量场，从而一次约束整段动作。
- **可借鉴点**：可以借鉴“整段 nominal chunk 必须带时间索引和安全元数据”的接口，以及 log-sum-exp 平滑多约束的思想。本库已具备 soft-min 行聚合，可继续用真实最小距离做影子诊断。
- **边界**：安全嵌入生成器会把保证绑定到模型和推理过程。MicroiMPC 的最终安全责任仍应留在外置 SCM，不能只依赖生成策略内部屏障。

## 3. 鲁棒 CBF 与在线不确定性

### 3.1 Robust Operational Space Control with Conformal Disturbance Bounds for Safe Redundant Manipulation

- **论文**：[arXiv:2607.00424](https://arxiv.org/abs/2607.00424)，Liu、Zhang、Lin，2026；IROS 2026。
- **摘要**：论文把扩张状态观测器（ESO）、滑窗 conformal prediction 与鲁棒 CBF 结合，用在线数据估计扰动变化界，避免固定最坏界带来的过度保守。作者在 7-DoF Franka Research 3 上报告 1 kHz 安全控制和毫米级跟踪。
- **大致方法**：ESO 估计操作空间总扰动；滑窗 conformal prediction 从近期残差得到分布无关的分位数界；鲁棒 CBF 用该界收紧安全约束。结论属于给定覆盖率下的实践概率保证，不是无条件确定性保证。
- **可借鉴点**：按测得的 `servo_delay_s` 对齐 command 与 servo，计算每窗执行误差对屏障的投影

  $$
  e_h=\left|\nabla_q h^\top(q_{\mathrm{servo}}-q_{\mathrm{command,aligned}})\right|,
  $$

  再将滑窗分位数加入安全距离：

  $$
  d_{\mathrm{robust}}=d_{\mathrm{base}}+Q_{1-\alpha}(e_h)+d_{\mathrm{dynamic}}.
  $$

  首版可以只做分位数估计，不必引入完整 ESO。
- **边界**：必须记录实际覆盖率、窗口长度和余量释放速率；样本突然换分布时应回退到固定保守余量。

### 3.2 Dynamic Constraint Reconstruction Based Control Barrier Functions

- **论文**：[arXiv:2607.15961](https://arxiv.org/abs/2607.15961)，Zhang 等，2026，预印本。
- **摘要**：论文面向受未知扰动和模型误差影响的高维机械臂，用在线扰动估计重建高阶 CBF 约束。仿真中的 4-DoF 挖掘机械臂在强扰动下保持零安全违反，并比固定鲁棒余量减少保守性。
- **大致方法**：ESO 估计 lumped disturbance，将估计值代入 HOCBF 约束；同时根据估计误差界增加安全余量，并给出前向不变性的充分条件。
- **可借鉴点**：把“估计的误差中心”和“估计误差上界”分开：前者用于改善预测，后者才用于安全收紧。MicroiMPC 可先对 command–servo 延迟和位置误差这样处理，避免用一个经验补偿增益替代安全模型。
- **边界**：当前结果主要是仿真，而且使用机械臂动力学与 HOCBF；本库执行接口是 command 位置流，不能直接套用力矩级观察器。

## 4. 高相对阶与递归可行性

### 4.1 A Model-Free Approach to Control Barrier Functions for Higher-Order Systems

- **论文**：[arXiv:2606.04790](https://arxiv.org/abs/2606.04790)，Lanza、Köhler 等，2026，预印本。
- **摘要**：论文把基于 prescribed-performance/funnel control 的 model-free CBF 从相对阶 1 推广到任意相对阶，并指出简单递推推广会失败。方法不要求完整动力学模型或完整状态测量，并在 7-DoF 机械臂的相对阶 2 问题上验证。
- **大致方法**：使用 funnel control 构造一组满足高阶屏障条件的控制子集，通过逐层误差变换约束输出及其高阶动态，而不是直接对一阶 CBF 反复求导后套公式。
- **可借鉴点**：本库以 jerk 为决策量时，距离屏障相对阶可达到 3。该论文适合作为“正式 HOCBF 是否能替代制动裕度”的理论对照，并提醒实现前必须检查离散采样、输入盒和导数可得性。
- **边界**：MORA 当前稳定提供的是距离、见证点、法向和点 Jacobian；三阶屏障通常还需要更高阶几何/运动导数。最近对切换也会破坏所需光滑性，因此不建议近期进入热路径。

## 5. 全局光滑安全函数与分层安全

### 5.1 Full-Body Dynamic Safety for Robot Manipulators: 3D Poisson Safety Functions

- **论文**：[arXiv:2604.21189](https://arxiv.org/abs/2604.21189)，Wilkinson 等，2026，预印本。
- **摘要**：论文从三维占用数据求解 Poisson 方程，得到全局光滑的单一安全函数；在机械臂表面采样并收缩自由空间后，对采样点施加任务空间 CBF。作者证明在给定采样分辨率和空间收缩下，采样点安全可推出连续机械臂表面不碰撞。
- **大致方法**：占用域先做 Pontryagin difference；在缓冲后的自由空间求 Poisson safety function；机械臂表面点查询函数值和梯度，再通过多约束 QP 实时过滤。
- **可借鉴点**：最有价值的是“采样分辨率必须对应一个可证明的几何收缩量”，以及用单一光滑场避免最近对梯度跳变的目标。可用于检查本库 link 表示和 soft-min 的误差界设计。
- **边界**：它要求占用网格和 PDE 求解，违反本项目“快层读取 MORA 凸块最近对”的当前合同。除非未来整体更换感知几何，不建议移植表示层。

### 5.2 Layered Safety: Enhancing Autonomous Collision Avoidance via Multistage CBF Safety Filters

- **论文**：[arXiv:2603.00338](https://arxiv.org/abs/2603.00338)，Yamaguchi 等，2026，预印本。
- **摘要**：论文提出两级安全架构：第一级预测安全滤波器在有限时域内生成安全短轨迹，第二级即时 CBF 过滤速度命令，并由全阶低层控制器跟踪。方法从机器人中心点云生成 Poisson safety function，并在多种足式机器人上验证。
- **大致方法**：局部占用图生成光滑 CBF；预测层处理轨迹级约束，即时层处理执行偏差。论文的全阶安全结论依赖速度命令被准确跟踪。
- **可借鉴点**：两层职责划分值得采用：规划/MIR 产生名义轨迹，SCM 负责短时预测安全，发送门禁负责 1 ms 有限差分。每层应有明确输入、保证范围和失败升级路径。
- **边界**：本库不能照搬其“准确跟踪速度命令”假设；GBT 接收位置样本，保证必须建立在实际发送 command 的有限差分上。

### 5.3 Geometry-Aware Predictive Safety Filters on Humanoids

- **论文**：[arXiv:2508.11129](https://arxiv.org/abs/2508.11129)，Bena 等，2025；Humanoids 2025。
- **摘要**：论文将 Poisson safety function 与 CBF 约束的非线性 MPC 结合，并把静态 Poisson 方程推广到参数化移动边界问题；通过 Minkowski 集运算考虑机器人几何，在人形和四足平台上实现预测安全过滤。
- **大致方法**：感知数据生成时间变化的安全函数，机器人几何被提升到配置/任务空间约束，NMPC 在预测时域内同时满足动力学和 CBF。
- **可借鉴点**：动态障碍不能只靠“当前帧距离”描述，还应显式带时间、速度界和预测时刻。本库现有

  $$
  d_{\mathrm{dynamic}}=v_{\mathrm{obs,max}}(t_{\mathrm{age}}+T_{\mathrm{window}}+t_{\mathrm{brake}})
  $$

  是同一问题的保守工程化表达；下一步应把每帧时间戳、速度界和预测使用的 snapshot version 固化到数据合同。
- **边界**：论文使用的 NMPC、平台动力学和几何场都不同，不支持直接替换本库窗口 jerk QP。

## 6. 感知表示直接进入控制

### 6.1 SplatCtrl: Perception-Action Coupling via Gaussian Scene Representations and Reactive Robot Control

- **论文**：[arXiv:2607.08948](https://arxiv.org/abs/2607.08948)，Jain、Choi，2026；ICRA 2026。
- **摘要**：论文用 RGB-D 流维护动态 3D Gaussian Splatting 场景，通过体素过滤和 Gaussian relocation 适应环境变化，并从各向同性 Gaussian 构造连续 SDF/碰撞概率，将其放入 CBF 进行机械臂反应式运动控制。
- **大致方法**：感知端更新 Gaussian 场；控制端查询连续距离与梯度；CBF 根据该梯度修正机器人动作，从而省去传统 mesh/凸分解中间表示。
- **可借鉴点**：可将其作为未来几何后端的性能基线，重点比较感知到可用梯度的延迟、动态更新一致性、梯度连续性和真实净空，而不是只比较距离查询耗时。
- **边界**：3DGS 到 SDF 的误差、动态重建失败和遮挡会直接进入安全约束。当前产品要求 MORA 拥有凸块场景，因此近期不应在 MicroiMPC 内再建一套 Gaussian 场景图。

## 7. 视觉约束与手眼协调

### 7.1 VisionSafeEnhanced VPC

- **论文**：[arXiv:2508.18937](https://arxiv.org/abs/2508.18937)，Wang 等，2025，预印本。
- **摘要**：论文面向机器人辅助手术的视野保持问题，将视觉预测控制、FoV CBF、Gaussian Process 残差模型和机会约束结合。作者在商业手术机器人上报告多目标任务中 99.92% 的目标可见率，并显著降低不必要的相机运动。
- **大致方法**：图像特征通过 image Jacobian 与关节速度关联；GPR 预测残差均值和协方差；FoV 半径按不确定性收紧；预测优化同时满足图像空间 CBF、关节限制和概率状态/输入约束。
- **可借鉴点**：MicroiMPC 在增加 Cartesian IK 入口后，可增加独立的 `VisibilityConstraintProvider`，把图像边界、正深度和标定误差转换为关于关节状态的屏障行。目标仍经 IK 变成 joint goal，不增加 Cartesian tracking cost。
- **边界**：论文依赖高斯误差和 GPR 校准；本库首版应优先采用确定性的 FoV 内缩边界，再逐步增加统计余量。

### 7.2 Robust Visual Servoing under Human Supervision for Assembly Tasks

- **论文**：[arXiv:2504.12506](https://arxiv.org/abs/2504.12506)，Fernandez-Ayala 等，2025，预印本。
- **摘要**：论文在 eye-in-hand 装配中用 CBF 保证 ArUco 标记四角持续处于相机视锥内，并针对手眼标定的平移和旋转误差收缩可用视场。系统在 6-DoF 移动机械臂装配任务上验证。
- **大致方法**：相机视锥由四个可见平面表示；标记角点到每个平面的有符号距离构成屏障，并增加正深度条件防止相机位于标记背面。标定误差通过收缩视锥和鲁棒约束处理。
- **可借鉴点**：这是最适合本库首个视觉 CBF 原型的方法。MORA 提供相机 FK/Jacobian 后，每个角点可生成少量线性化屏障行；先支持固定目标点或标记角点，再研究复杂遮挡。
- **边界**：保持在视锥内只是“可见”的必要条件，不能处理机械臂或环境对视线的遮挡。遮挡需要额外的 camera-target 视线与凸块净空查询。

## 8. 建议的落地实验

### 8.1 在线执行误差余量

1. 用现有 TRACE 对齐 command 与 servo，按速度区间统计 $e_h$。
2. 离线回放比较固定余量、滑窗 99% 分位数和最坏值余量。
3. 验收 coverage、最小真实间隙、slack、到达时间和余量抖动。
4. 只有覆盖率稳定后，才允许在线余量低于当前固定保守值。

### 8.2 显式 backup 终端检查

1. 从每个预测末端执行确定性的 jerk-limited brake rollout。
2. 检查 rollout 全程的关节盒、有限差分盒和真实凸块净空。
3. 对比现有“slack 超限再停”和“无终端证书不发送”的失败边界。
4. 验收动态障碍 stale、QP 未收敛和目标被完全阻挡三类场景。

### 8.3 名义轨迹 + SCM

1. 用 MIR 生成无障碍名义 $q,v,a,j$，SCM 最小化对名义 jerk 的偏离。
2. 在空旷、擦边和深穿三组路径上比较现有 SGR。
3. 记录 RMS $\Delta j/j_{\max}$、符号翻转、solve p99、最小净空和到达时间。
4. 空旷时应接近 MIR；有障碍时仍由 SCM 停住，不要求快层自行换边。

### 8.4 视觉 CBF

1. 先做静态 AprilTag/ArUco 四角 FoV + 正深度约束。
2. 注入手眼外参误差，验证收缩视锥是否覆盖真实像素边界。
3. 再增加 camera-target 线段对凸块的遮挡净空。
4. 验收目标持续可见率、最小像素边界、标定误差覆盖和对碰撞 CBF 的冲突诊断。

## 9. 推荐阅读顺序

1. [Safety-Aware Performance Boosting](https://arxiv.org/abs/2603.19361)：理解 PSF、backup 与性能控制器的边界。
2. [Conformal Disturbance Bounds](https://arxiv.org/abs/2607.00424)：最接近本库可立即利用的数据闭环。
3. [Layered Safety](https://arxiv.org/abs/2603.00338)：理解名义规划、预测过滤和执行层的职责分离。
4. [Robust Visual Servoing](https://arxiv.org/abs/2504.12506)：最容易落地的视觉 CBF 原型。
5. [3D Poisson Safety Functions](https://arxiv.org/abs/2604.21189) 与 [SplatCtrl](https://arxiv.org/abs/2607.08948)：作为未来几何后端对照，不作为当前实现前置。

工程路线仍以 [roadmap.md](../docs/roadmap.md) 为准；方法取舍及明确拒绝项见 [survey.md](../docs/survey.md)。
