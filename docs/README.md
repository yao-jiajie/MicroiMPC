# 文档导航

产品定义在 [product.md](product.md)；给实现 Agent 的硬规则在 [AGENTS.md](../AGENTS.md)；构建与安装入口在根目录 [README.md](../README.md)。

本库做手眼协同的**关节空间**运动：笛卡尔目标先经 MORA 逆解成关节目标，障碍是凸块（今天是离线单元，目标是点云在线凸分解），快层用窗口 jerk QP + CBF 下发 1 ms 关节位置流——引导模式称**可停目标镇定（SGR）**，CBF 打开时整个栈称 **SCM（SGR-CBF-MPC）**。

**前提（默认已知，不需要实验验证）：局部梯度没有全局视野。** 快层（SGR / CBF / 任何零空间机制）看穿障碍、规划绕行在构造上不可能——这是设计前提，不是待验证假设；全局到达只存在于专门设计的机制（今天：离线 RRT 慢层；明天：规划线程）。各算法文档与 experiments.md 不会为"局部机制没有全局能力"设计验证实验，局部机制只测局部行为。

## 阅读顺序

1. [product.md](product.md) — 产品做什么：手眼、关节目标、动态障碍、与 MORA / MIR 的边界
2. [survey.md](survey.md) — 方法调研：为什么是窗口 MPC + CBF，而不是纯 MPC、CLF+CBF、RRT、序列凸化；§7 是 2025–2026 前沿对照（采纳 / 观察 / 拒绝），§8 是顺滑（快速抖动）根因与路线
3. [regulate.md](regulate.md) — 可停目标镇定（SGR）算法正文：可停集合、QP、CBF 进代价、换边边界
4. [roadmap.md](roadmap.md) — 现在代码在跑什么、下一步做什么

## 按题目下钻

| 题目 | 文档 |
| --- | --- |
| 算法依据 | [experiments.md](experiments.md) — 测过、因此这样选的数字 |
| 几何与屏障 | [collision_avoidance_cbf.md](collision_avoidance_cbf.md) — $(h,\nabla_q h)$ 合同与查询 |
| 零空间 / 冗余 | [sgr_nullspace_escape.md](sgr_nullspace_escape.md) — SGR 与零空间逃逸：问题、机制、推导、现状实现 |
| 感知 | [perception.md](perception.md) — 本库只读 MORA 环境快照；[mora_todo.md](mora_todo.md) — MORA 要补的环境 / IK 缺口 |
| 工程 | [technical.md](technical.md) — 构建、API、命名；[threads.md](threads.md) — 线程角色与邮箱；[protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) — Agilebot 线协议 |
| 调参 | [tuning.md](tuning.md) — 旋钮地图、已测结论、工具与症状对照、缺口 |

---

公式：行内 `$...$`、独立行 `$$...$$`（GitLab 渲染）；不用 `\(...\)` / `\[...\]`。
