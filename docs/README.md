# 文档导航

**MicroiMPC**（`microi_mpc`）是一套用于机器人目标跟踪与局部避障的 **C++17 关节空间运动控制库**，结合模型预测控制（MPC）与控制屏障函数（CBF），面向手眼协同、视觉引导和点对点运动等场景。自由度与关节限幅按所加载模型配置。

视觉传感器在任务空间感知目标工件与障碍物；调用方使用 MORA 逆运动学（IK）将笛卡尔目标转换为关节目标，再交给本库。本库在关节空间中求解优化问题并生成运动命令。仓库示例和验证场景使用 C12A，当前实机集成通过 Agilebot 接口发送采样间隔为 1 ms 的轨迹；`MicroiMPC` 内置的 IK 入口尚未实现。

核心控制层在每个控制周期求解一次二次规划（QP），以预测时域内分段恒定的加加速度（jerk）为决策变量，并加入关节限幅与控制屏障函数（CBF）约束。系统支持两类参考控制策略：

1. **参考策略（Reference Policy）**：
    - **可停目标镇定（Stoppable-Goal Regulation, SGR，代码对应 `Regulate` 模式）**：适用于静态点对点与逐路点引导。按各关节的运动学限幅，将设定点投影到预测时域内可到达并停稳的区间；终端代价促使速度与加速度趋于零。
    - **预测安全滤波（Predictive Safety Filter, PSF，代码对应 `PSF` 模式）**：适用于运动目标跟随，接收带时间的名义参考状态序列，允许时域末端以非零速度运动。参考用于跟踪代价，CBF 约束和位置、速度、加速度、加加速度的上下界用于约束命令。
2. **运行时没有执行状态机**：仍维护已提交命令及参考数据，但不设置跟踪、回退等执行状态。`active_cbf` / `nominal_error_rad` / `reference_age_s` 用于诊断；参考缺失或过期时，以当前命令位置生成可停保持设定点。

---

## 设计前提

**基于局部梯度的反应式控制器（Reactive Controller）不具备全局几何连通性感知能力**。本库的实时控制层（快层）依赖当前及选定预测构型处的距离与梯度，其职责是：

- 在关节运动学限幅内生成命令，并在选定预测结点施加局部线性化几何约束；
- 在障碍阻挡时限制接近运动，并报告松弛量、停滞或候选命令拒绝原因；
- 将选择绕行路径的任务交给全局规划层。

局部线性化、软约束、有限求解精度及结点间未检查的距离变化，限制了当前实现的安全保证。求解成功不等于连续时间无碰撞，也不证明后续每个控制周期都有可行解。

全局路径搜索由慢速规划层负责。目前已实现基于 MORA RRT-Connect 的离线路点链和调用方逐路点执行；在线规划线程与路点缓存尚未实现。

## 常用术语

| 术语 | 本库中的含义 |
| --- | --- |
| 控制窗口 / 预测时域 | 控制窗口是一次实际执行的轨迹段，通常为 16 ms；预测时域包含未来 $N$ 个窗口，默认 $N=16$，总长 256 ms。 |
| 预测结点（knot） | 每个预测窗口末端的离散状态。结点满足约束不自动保证结点之间的几何净空。 |
| 命令状态（command） / 伺服反馈（servo） | 命令状态是已发送轨迹的解析位置、速度和加速度；伺服反馈是机器人测得的实际状态。下一窗口从命令状态接续。 |
| 名义参考（nominal reference） | 希望命令跟随的带时间状态序列；它用于性能代价，本身不构成安全证明。 |
| 约束行（row） | QP 约束矩阵中的一条线性等式或不等式。安全行（Safety）约束预测净空，衰减行（Decay）限制屏障值的下降速度。 |
| 松弛变量（slack） | 用非负变量 $\xi$ 放宽软约束，并在目标函数中惩罚其大小。正松弛量不等于真实几何穿透，也不证明去掉松弛后的问题不可行。 |
| 硬约束 / 软约束 | 硬约束不含松弛变量；软约束允许用松弛变量放宽下界。实际验收仍受数值容差影响。 |
| 线性化锚点（anchor） / SCP | 锚点是计算距离与梯度的构型；序列凸规划（SCP）在预测构型重新查询几何并更新线性化模型。 |
| 盒约束（box constraint） | 各分量独立的上下界，例如每个关节的速度范围；这里不指障碍物的包围盒。 |
| 见证点（witness point） | 碰撞查询返回的最近点或穿透计算点，用于构造距离和局部梯度。 |
| 热启动 / 冷启动 | 热启动使用上一轮求解信息初始化；冷启动重新初始化求解器。 |
| 墙钟耗时（wall time） / P99 | 墙钟耗时是实际经过的时间；P99 是第 99 百分位耗时，不是最坏执行时间上界。 |
| 闭环验证 | 连续执行“生成参考—求解—提交—更新状态”并观察结果；该用语本身不表示已完成实机验证或稳定性证明。 |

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
    - [algorithm_flowchart.md](algorithm_flowchart.md) — 当前 `working_set8` 全链路流程图，以及原生 QP 工作集修正、SCP、几何验收、失败回退和多目标接续。
    - [c12a_sphere_model.md](c12a_sphere_model.md) — C12A 本体逐连杆误差预算的 606 球资产、完整覆盖数值检查、交互预览与重建；当前独立球/样条绑定见环境场文档 §16、17。
    - [environment_bspline.md](environment_bspline.md) — 真实 MORA 静态环境的有限区域 B 样条场、误差、每连杆最多三条环境行、SHUA 每碰撞组一条自碰撞行、八线程查询及独立 HPIPM 对照；§23 记录部分排序和系数打包，§24 记录硬行初选，§25 记录调用方参与、固定缓冲、缓存准入、空间雅可比前缀及动力学初选的最大耗时复测。
    - [max_latency_strategy_research.md](max_latency_strategy_research.md) — 面向完整周期最大耗时，从任务调度、缓存/内存、QP、准备/反馈分离、编译、GPU、控制分块及系统隔离比较可实施策略与边界。
    - [acceleration_strategy_research.md](acceleration_strategy_research.md) — 加速资料与源码对照；同输入重放、新版 hot-start、状态缩放、可达范围行筛选与支撑复用已实施，跨姿态距离证书、输入分组与准备/反馈仍待研究。
    - [n32_acceleration_research.md](n32_acceleration_research.md) — 以 17.344 ms 均值/22.398 ms P99 为起点的 16 ms 研究；后续已接入受限行集、违规增行、最优性筛选、环境场跨姿态下界与动态调度，实施和闭环结果见环境场 §22。
    - [shua_acceleration_analysis.md](shua_acceleration_analysis.md) — SHUA 全局/分组最小值的隔离计时及四项加速方案的依据；实施与分阶段闭环结果见环境场文档 §18。
    - [prediction_geometry.md](prediction_geometry.md) — 原生 HPIPM、全硬几何不等式、逐结点接触更新、信赖域与真实几何验收；与旧 CBF 策略的区别。
    - [relative_motion_cbf.md](relative_motion_cbf.md) — 外生运动下的相对闭合速度、制动裕度、预测安全/decay 行与接口（首版及待完成边界）。
    - [collision_avoidance_cbf.md](collision_avoidance_cbf.md) — Safety/Decay 行架构、KnotSelection 统一结点选择、速度自适应制动包络、共享 slack、以及旧接口迁移。
    - [soft_min_cbf.md](soft_min_cbf.md) — 多碰撞候选的 LSE / soft-min 聚合、对向行保护、共享 slack、SCP 交互、实现审计与实验记录。
    - [qp_solver_backends.md](qp_solver_backends.md) — 窗 QP 怎么写、OSQP / Clarabel / PIQP 怎么解、形式审计与选型。

4. **验证、调参与协议**：
   - [experiments.md](experiments.md) — 全部实测数据：消融、求解器对照、SCP、零空间、刹车裕度、Hard-CBF 审计、双臂 N=1。
    - [tuning.md](tuning.md) — 参数说明、推荐配置与异常诊断。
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
| **离线几何资产与独立实验** | [c12a_sphere_model.md](c12a_sphere_model.md)<br>[environment_bspline.md](environment_bspline.md) | 机器人球覆盖、静态环境样条、误差与梯度、筛选及完整周期对照 |
| **优化计算与求解器** | [qp_solver_backends.md](qp_solver_backends.md)<br>[prediction_geometry.md](prediction_geometry.md) | 三种 condensed 后端、原生 HPIPM OCP-QP、预测几何更新与验收 |
| **实测验证** | [experiments.md](experiments.md) | 消融、求解器、SCP、零空间、刹车裕度、Hard-CBF、N=1 |
| **系统架构与接口** | [technical.md](technical.md)<br>[threads.md](threads.md)<br>[protocol_agilebot_realtime.md](protocol_agilebot_realtime.md)<br>[mora_todo.md](mora_todo.md) | C++17 接口、线程与邮箱、16 ms / 1 ms 传输时序、MORA 缺口 |
| **工程调参与路线** | [tuning.md](tuning.md)<br>[roadmap.md](roadmap.md) | 推荐配置、诊断、里程碑 |

---

> **数学排版规范**：正文行内数学符号统一采用 `$...$`，独立块级公式统一采用 `$$...$$`，以保证在 GitLab / GitHub / Typora 等渲染引擎中的兼容呈现。
