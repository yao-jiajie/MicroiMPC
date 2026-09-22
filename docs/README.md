# 文档导航与技术架构体系

本代码库名为 **MicroiMPC**（`microi_mpc`），是一套专为工业机器人（以 JBT / Agilebot GBT C12A 为标准验证平台）手眼协同作业设计的**关节空间模型预测控制（MPC）与控制屏障函数（CBF）运动控制库**。

系统面向手眼协同与视觉引导场景：视觉传感器（如 3D 点云相机、位姿估计系统）在任务空间感知目标工件与动态障碍物，系统在控制入口利用 MORA 逆运动学（IK）将笛卡尔空间目标映射至关节空间，优化、滤波与安全验证均严格在关节空间中闭环求解，最终向底层控制器（Agilebot 控制柜）输出满足逐毫秒物理限幅的 1 ms 关节位置轨迹流。

核心控制层采用分层滚动窗口常加加速度（jerk）二次规划（QP），结合控制屏障函数（CBF）构建局部主动安全包络。系统支持两类参考控制策略：
1. **参考策略（Reference Policy）**：
   - **可停目标镇定（Stoppable-Goal Regulation, SGR，代码对应 `Regulate` 模式）**：适用于静态点对点与单断点引导，在预测时域内将设定点投影至严格可停车集合，末端约束驱动速度与加速度归零。
   - **预测安全滤波（Predictive Safety Filter, PSF，代码对应 `PSF` 模式）**：适用于视觉引导下的动态运动目标跟随，通过名义状态序列接收连续时间参考轨迹，允许时域末端以非零速度运动；CBF 行与四阶限幅盒是唯一安全边界，参考只进性能代价。
2. **运行时是**无状态**的**：没有执行状态机；`active_cbf` / `nominal_error_rad` / `reference_age_s` 是纯诊断，参考缺失或过期时保持在当前 command。

---

## 控制架构设计基石与局部/全局边界

根据机器人运动规划与局部控制的经典理论，**基于局部梯度的反应式控制器（Reactive Controller）不具备全局几何连通性感知能力**。本库的实时安全控制层（快层）仅依赖机器人当前构型邻域内的带符号欧几里得距离与局部法向梯度，其数学与工程职责被严格限定为：
- 保证当前构型及其短期前瞻轨迹在动力学物理限幅与几何约束下的**局部安全不变性**；
- 遇到不可穿透的障碍阻挡或相向约束夹击时，安全减速、驻留并上报状态；
- **不承担跨越非凸障碍、选择同伦绕行方向（Homotopy / Winding Choice）的全局重规划任务**。

全局无碰路径搜索由慢速规划层（离线或异步规划线程，基于 MORA RRT-Connect 算法）负责，通过路点缓存解耦交互。

---

## 推荐阅读路径

1. **核心概念与架构导引**：
   - [product.md](product.md) — 系统边界、输入/输出数据流、坐标系转换及与 MORA、MicroiRuckig（MIR）的接口隔离规范。
   - [team_share.md](team_share.md) / [team_share_v2.md](team_share_v2.md) — 系统架构演进：从点镇定（SGR）到动态轨迹跟踪（Track）的形式化推导与设计哲学。

2. **方法论与控制理论**：
   - [survey.md](survey.md) — 控制体系方法论选型：对比纯 MPC、速度级 CLF-CBF、序列凸化与当前窗口 MPC-CBF 方案；前沿理论对照与顺滑性机理分析。
   - [regulate.md](regulate.md) — 可停目标镇定（SGR）理论正文：相空间可停车集合、人工平衡点投影、常加加速度参数化及相对阶处理。
   - [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md) — 0.3.0 动态参考跟踪（Track）与确定性安全回退（Fallback）的理论与状态机规范。
   - [target_tracking.md](target_tracking.md) — 当前目标闭环：`updateTarget()`、内部 MIR 参考工作线程、prepare/commit 与 MPCSolver 迁移。

3. **安全理论深度专题与求解器**：
   - [hocbf_and_hard_cbf_analysis.md](hocbf_and_hard_cbf_analysis.md) — 三阶高相对阶屏障函数（HOCBF）几何瓶颈、硬约束 CBF-MPC 递归可行性理论与双臂 N=1 实验机理分析。
   - [hocbf_psf_hard_cbf_jerk_filter_report.md](hocbf_psf_hard_cbf_jerk_filter_report.md) — HOCBF 预测安全滤波（PSF）路线、硬约束 CBF 机制与加加速度（Jerk）滤波模式实测研究报告。
   - [collision_avoidance_cbf.md](collision_avoidance_cbf.md) — 构型空间带符号距离、法向雅可比投影与离散时间安全约束构建。
   - [admm_vs_clarabel.md](admm_vs_clarabel.md) — ADMM（OSQP）和 Clarabel 内点法在这道窗 QP 上各走哪一步、截断和热启动差在哪里。
   - [clarabel.md](clarabel.md) / [scp_pipeline.md](scp_pipeline.md) / [qp_form_report.md](qp_form_report.md) — 二次规划求解器能力对照、序列凸规划（SCP）重线性化与优化问题条件数审计。

4. **系统验证、实机调参与软硬件协议**：
   - [experiments.md](experiments.md) / [n1_dual_arm_experiments.md](n1_dual_arm_experiments.md) / [brake_margin_evaluation.md](brake_margin_evaluation.md) — 实测实验数据矩阵、参数消融对比与减速裕度有效性分析。
   - [tuning.md](tuning.md) — 工业机柜部署调参指南、参数敏感度分析与异常诊断手册。
   - [threads.md](threads.md) / [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) — 实时线程拓扑结构、无锁数据缓存协议与 Agilebot 实时底层通信规程。
   - [roadmap.md](roadmap.md) — 当前实现全景、功能完备度审计与演进路线图。

---

## 专题索引矩阵

| 专题领域 | 核心文档 | 核心理论/技术内容 |
| :--- | :--- | :--- |
| **控制理论与算法** | [regulate.md](regulate.md)<br>[survey.md](survey.md)<br>[sgr_nullspace_escape.md](sgr_nullspace_escape.md) | 可停车集合（Rest-Reachable Set）、相空间投影、零空间切向避障机制、方法论选型对比 |
| **动态参考与安全滤波**| [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md)<br>[nominal_trajectory_filter.md](nominal_trajectory_filter.md)<br>[mir_nonconvex_cbf_filter.md](mir_nonconvex_cbf_filter.md) | 预测安全滤波器（PSF）、MIR 在线时间参数化、动态窗口校验、非凸流形安全验收 |
| **高阶安全与几何约束**| [hocbf_and_hard_cbf_analysis.md](hocbf_and_hard_cbf_analysis.md)<br>[collision_avoidance_cbf.md](collision_avoidance_cbf.md) | 相对阶 3 理论推导、递归可行性（Recursive Feasibility）、终端不变集、接触对连续性 |
| **优化计算与求解器** | [admm_vs_clarabel.md](admm_vs_clarabel.md)<br>[qp_form_report.md](qp_form_report.md)<br>[clarabel.md](clarabel.md)<br>[scp_pipeline.md](scp_pipeline.md) | 稀疏二次规划重构、内点法（IPM）与 ADMM 对比、序列凸化逐点重新线性化 |
| **实测验证与性能审计**| [experiments.md](experiments.md)<br>[n1_dual_arm_experiments.md](n1_dual_arm_experiments.md)<br>[brake_margin_evaluation.md](brake_margin_evaluation.md) | 完整实验消融记录、N=1 单步控制破坏性测试、离线仿真下减速裕度承重边界 |
| **系统架构与接口规程**| [product.md](product.md)<br>[technical.md](technical.md)<br>[target_tracking.md](target_tracking.md)<br>[threads.md](threads.md)<br>[protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) | 跨库职责划分、C++17 接口抽象、目标更新与参考闭环、实时线程安全性、16 ms/1 ms 混合周期传输时序 |
| **感知与外部环境集成**| [perception.md](perception.md)<br>[mora_todo.md](mora_todo.md) | MORA 碰撞环境接入约定、动态拓扑快照机制、逆运动学求解器要求 |
| **工程调参手册** | [tuning.md](tuning.md)<br>[roadmap.md](roadmap.md) | 推荐参数配方、现象诊断决策树、开发里程碑审计 |

---

> **数学排版规范**：正文行内数学符号统一采用 `$...$`，独立块级公式统一采用 `$$...$$`，以保证在 GitLab / GitHub / Typora 等渲染引擎中的兼容呈现。
