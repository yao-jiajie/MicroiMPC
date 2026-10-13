# 文档导航与技术架构体系

本代码库名为 **MicroiMPC**（`microi_mpc`），是一套专为工业机器人（以 JBT / Agilebot GBT C12A 为标准验证平台）手眼协同作业设计的**关节空间模型预测控制（MPC）与控制屏障函数（CBF）运动控制库**。

系统面向手眼协同与视觉引导场景：视觉传感器（如 3D 点云相机、位姿估计系统）在任务空间感知目标工件与动态障碍物，系统在控制入口利用 MORA 逆运动学（IK）将笛卡尔空间目标映射至关节空间，优化、滤波与安全验证均严格在关节空间中闭环求解，最终向底层控制器（Agilebot 控制柜）输出满足逐毫秒物理限幅的 1 ms 关节位置轨迹流。

核心控制层采用分层滚动窗口常加加速度（jerk）二次规划（QP），结合控制屏障函数（CBF）构建局部主动安全包络。系统支持两类参考控制策略：
1. **参考策略（Reference Policy）**：
   - **可停目标镇定（Stoppable-Goal Regulation, SGR，代码对应 `Regulate` 模式）**：适用于静态点对点与单断点引导，在预测时域内将设定点投影至严格可停车集合，末端约束驱动速度与加速度归零。
   - **预测安全滤波（Predictive Safety Filter, PSF，代码对应 `PSF` 模式）**：适用于视觉引导下的动态运动目标跟随，通过名义状态序列接收连续时间参考轨迹，允许时域末端以非零速度运动；CBF 行与四阶限幅盒是唯一安全边界，参考只进性能代价。
2. **运行时是**无状态**的**：没有执行状态机；`active_cbf` / `nominal_error_rad` / `reference_age_s` 是纯诊断，参考缺失或过期时保持在当前 command。

---

## 设计前提

根据机器人运动规划与局部控制的经典理论，**基于局部梯度的反应式控制器（Reactive Controller）不具备全局几何连通性感知能力**。本库的实时安全控制层（快层）仅依赖机器人当前构型邻域内的带符号欧几里得距离与局部法向梯度，其数学与工程职责被严格限定为：
- 保证当前构型及其短期前瞻轨迹在动力学物理限幅与几何约束下的**局部安全不变性**；
- 遇到不可穿透的障碍阻挡或相向约束夹击时，安全减速、驻留并上报状态；
- **不承担跨越非凸障碍、选择同伦绕行方向（Homotopy / Winding Choice）的全局重规划任务**。

全局无碰路径搜索由慢速规划层（离线或异步规划线程，基于 MORA RRT-Connect 算法）负责，通过路点缓存解耦交互。

---

## 推荐阅读路径

1. **入门与产品边界**：
   - [lecture.md](lecture.md) — 入门讲义：问题、两层结构、SGR 与 PSF、CBF、求解器与实测结论，一篇串起来。
   - [product.md](product.md) — 系统边界、输入/输出数据流、感知快照约定，以及与 MORA、MicroiRuckig（MIR）的接口隔离。

2. **方法论与控制理论**：
   - [survey.md](survey.md) — 方法选型：纯 MPC、速度级 CLF-CBF、序列凸化与当前窗口 MPC-CBF 方案的对照。
   - [regulate.md](regulate.md) — 可停目标镇定（SGR）正文：可停车集合、设定点投影、常加加速度参数化。
   - [psf.md](psf.md) — 预测安全滤波（PSF）正文：`updateTarget()`、三种参考来源、prepare/commit、结束/缺失/过期处理与 MIR 边界。
   - [sgr_nullspace_escape.md](sgr_nullspace_escape.md) — 零空间切向机制为什么不能代替选择绕行方向（研究专题）。

3. **安全约束与求解器**：
    - [terminal_stoppable_cbf_design.md](terminal_stoppable_cbf_design.md) — Safety/Decay 的统一 KnotSelection、独立硬度/margin、共享 slack、可停条件及旧接口迁移。
    - [relative_motion_cbf.md](relative_motion_cbf.md) — 外生运动下的相对闭合速度、制动裕度、预测安全/decay 行与接口（首版及待完成边界）。
      - [collision_avoidance_cbf.md](collision_avoidance_cbf.md) — 带符号距离、法向雅可比、离散 CBF 行、SCP 重线性化、松弛量含义，以及为什么不用 HOCBF、硬约束的几种做法。
      - [soft_min_cbf.md](soft_min_cbf.md) — 多碰撞候选的 LSE / soft-min 聚合、对向行保护、共享 slack、SCP 交互、实现审计与实验记录。
   - [qp_solver_backends.md](qp_solver_backends.md) — 窗 QP 怎么写、OSQP / Clarabel / PIQP 怎么解、形式审计与选型。

4. **验证、调参与协议**：
   - [experiments.md](experiments.md) — 全部实测数据：消融、求解器对照、SCP、零空间、刹车裕度、Hard-CBF 审计、双臂 N=1。
   - [tuning.md](tuning.md) — 参数地图、推荐配方与现象诊断。
   - [technical.md](technical.md) — 构建、C++/Python API、错误码与候选解接受规则。
   - [threads.md](threads.md) / [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) — 线程角色、邮箱与 Agilebot 实时通信协议。
   - [mora_todo.md](mora_todo.md) — 需要 MORA 补齐的环境 / IK 能力。
   - [roadmap.md](roadmap.md) — 现在在跑什么、下一步做什么。

已不再适用的设计（0.3.0 Track/Fallback 状态机、QP-free MIR 候选修正）放在 `archive/notes/`，只作追溯。论文在 `archive/papers/`，旧代码片段在 `archive/code/`。

---

## 专题索引矩阵

| 专题领域 | 核心文档 | 内容 |
| :--- | :--- | :--- |
| **入门** | [lecture.md](lecture.md)<br>[product.md](product.md) | 整体讲解、产品边界、感知快照约定 |
| **控制理论与算法** | [regulate.md](regulate.md)<br>[psf.md](psf.md)<br>[survey.md](survey.md)<br>[sgr_nullspace_escape.md](sgr_nullspace_escape.md) | 可停车集合、预测安全滤波、方法选型、零空间切向机制 |
| **安全与几何约束** | [collision_avoidance_cbf.md](collision_avoidance_cbf.md)<br>[soft_min_cbf.md](soft_min_cbf.md) | 离散 CBF、SCP、松弛量、LSE/soft-min、对向约束与实现审计 |
| **优化计算与求解器** | [qp_solver_backends.md](qp_solver_backends.md) | 窗 QP 形式、三种算法、条件数与屏障行审计 |
| **实测验证** | [experiments.md](experiments.md) | 消融、求解器、SCP、零空间、刹车裕度、Hard-CBF、N=1 |
| **系统架构与接口** | [technical.md](technical.md)<br>[threads.md](threads.md)<br>[protocol_agilebot_realtime.md](protocol_agilebot_realtime.md)<br>[mora_todo.md](mora_todo.md) | C++17 接口、线程与邮箱、16 ms / 1 ms 传输时序、MORA 缺口 |
| **工程调参与路线** | [tuning.md](tuning.md)<br>[roadmap.md](roadmap.md) | 推荐配方、诊断、里程碑 |

---

> **数学排版规范**：正文行内数学符号统一采用 `$...$`，独立块级公式统一采用 `$$...$$`，以保证在 GitLab / GitHub / Typora 等渲染引擎中的兼容呈现。
