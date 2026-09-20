# 文档导航

产品定义在 [product.md](product.md)；给实现 Agent 的硬规则在 [AGENTS.md](../AGENTS.md)；构建与安装入口在根目录 [README.md](../README.md)。

本库做手眼协同的**关节空间**运动：笛卡尔目标先经 MORA（负责运动学、逆解和碰撞检测的库）逆解成关节目标，障碍以凸块表示；当前加载静态单元，并可更新预注册固定形状障碍的位姿，后续再接 MORA 的点云在线凸分解与动态快照（某一时刻场景数据的完整副本）。实时控制层（快层）用窗口 jerk QP（二次规划）+ CBF（控制屏障函数，用来衡量离碰撞还有多少安全余量的函数）下发 1 ms 关节位置流——参考策略分两种：静止目标称**可停目标镇定（SGR，代码 `Regulate`）**，移动参考跟踪代码 `Track`；二者共用安全执行内核。CBF 打开且策略为 `Regulate` 时该组合称 **SCM（SGR-CBF-MPC，MPC 指模型预测控制）**。0.3.0 的安全执行状态为 `Following` / `Deviating` / `FallbackBraking` / `Held`，`Fallback` 是执行状态而非第三种参考；参考只作性能输入，安全仍由 CBF 和 `StoppableBackup` 决定。术语模型与迁移见 [reference_execution_architecture_refactor.md](reference_execution_architecture_refactor.md)。

## 设计前提

实时层只能使用当前位置附近的距离和梯度，因此能保证局部安全，却不能看穿障碍或决定从哪一侧绕行。全局路线由慢速参考层（慢层）规划：当前是离线 RRT（快速扩展随机树，一种采样式路径规划方法）路点链，后续再接在线规划线程。实验只评价实时层的平滑性、安全余量、计算时间和正确停车，不再重复验证“局部方法不能完成全局规划”。

## 阅读顺序

1. [team_share.md](team_share.md) — 组内分享稿：用一条主线说明 MPC、SGR、CBF、实时发送和实时层与慢速层的边界；[team_share_v2.md](team_share_v2.md) — 从 SGR 到 Track：减速信息从哪里来，为什么运动中不截断可停车设定点，末端收敛与保底制动分别负责什么

2. [product.md](product.md) — 产品做什么：手眼、关节目标、动态障碍、与 MORA / MIR（MicroiRuckig，按时间生成参考轨迹的库）的边界

3. [survey.md](survey.md) — 方法调研：为什么是窗口 MPC + CBF，而不是纯 MPC、CLF（控制李雅普诺夫函数）+CBF、RRT、序列凸化；§7 是 2025–2026 前沿对照（采纳 / 观察 / 拒绝），§8 是顺滑（快速抖动）根因与路线

4. [regulate.md](regulate.md) — 可停目标镇定（SGR）算法正文：可停车集合（从当前状态出发，能在位置、速度、加速度限幅内停下来的状态集合）、QP、CBF 加入代价函数、绕行方向切换的边界

5. [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md) — 0.3.0 Track / Fallback：移动参考、输入准入、每窗回退验证与状态机；[reference_execution_architecture_refactor.md](reference_execution_architecture_refactor.md) — 将 Regulate/Track 参考策略与 Fallback 安全执行状态解耦的重构方案

6. [roadmap.md](roadmap.md) — 现在代码在跑什么、下一步做什么

## 按题目下钻

| 题目 | 文档 |
| --- | --- |
| 算法依据 | [experiments.md](experiments.md) — 测过、因此这样选的数字；[qp_form_report.md](qp_form_report.md) — 窗口 QP 形式审计：非 CBF 工程项 + 安全约束行形式，哪些能优化、哪些不能 |
| 移动参考 / 回退 | [trajectory_tracking_visual_guidance.md](trajectory_tracking_visual_guidance.md) — Track 模式；[nominal_trajectory_filter.md](nominal_trajectory_filter.md) — 参考轨迹（nominal，即 MIR 生成的期望轨迹）+ QP 滤波的工程展开 |
| 无 QP 轨迹修正研究 | [mir_nonconvex_cbf_filter.md](mir_nonconvex_cbf_filter.md) — 借鉴 MIR 的边界状态候选搜索、非线性安全约束验收与执行约定（设计研究，未实现） |
| 几何与安全约束 | [collision_avoidance_cbf.md](collision_avoidance_cbf.md) — $(h,\nabla_q h)$ 约定与查询 |
| 零空间 / 冗余 | [sgr_nullspace_escape.md](sgr_nullspace_escape.md) — SGR 与零空间逃逸：问题、机制、推导、现状实现 |
| 感知 | [perception.md](perception.md) — 本库当前使用 MORA 凸体场景，未来切换不可变环境快照；[mora_todo.md](mora_todo.md) — MORA 要补的环境 / IK（逆解）缺口 |
| 工程 | [technical.md](technical.md) — 构建、API、命名；[threads.md](threads.md) — 线程角色与只保留最新一帧的缓存（单生产者、单消费者）；[protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) — Agilebot 线协议 |
| 调参 | [tuning.md](tuning.md) — 参数总览、已测结论、工具与现象对照、缺口；[brake_margin_evaluation.md](brake_margin_evaluation.md) — 减速裕度开/关的仿真评估与适用边界 |
| 求解器对照 | [clarabel.md](clarabel.md) — Clarabel 能力清单 vs 本库 OSQP（一种常用的二次规划求解器）窗口 QP（可选后端，默认仍 OSQP）；[scp_pipeline.md](scp_pipeline.md) — CBF 逐预测点（QP 时域上的离散时刻，每个预测点间隔一个控制窗）重新线性化的实验 pipeline（默认关） |

---

公式：行内 `$...$`、独立行 `$$...$$`（GitLab 渲染）；不用 `\(...\)` / `\[...\]`。
