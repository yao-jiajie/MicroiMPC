# C12A 逐连杆预算球模型：30 mm 环境安全距离

MicroiMPC 用于关节空间目标跟踪与局部避障。本目录记录当前独立球/B 样条实验，
模型为 **606 球**（539 个运动球、67 个固定底座球），link3 外凸预算 8 mm、link5 4 mm，其余 10 mm。
旧的 456 球绑定及运行结果已覆盖，不保存旧资产副本。

运行使用 30 mm 环境净空、1 mm 自碰撞净空和 0.1 mm 场修正。
环境查询由球/B 样条承担，自碰撞由 SHUA 球—球查询承担；MORA 提供场景、FK 和雅可比。
SHUA 每组启用连杆配对输出一条硬约束，另扣除 0.01 mm FP32 数值预留。
当前独立组已启用完整候选净空查询、共享包围树更新、合格候选提前结束及 HPIPM 行维度压缩。

**2026-11-03 的 15 ms 实验**：在前缀雅可比、动力学提示、5 mm 初选余量与八个工作线程
配置上，显式使用 `hpipm_mu0=.1`、`hpipm_split_step=1`。原目标 N=32 的 2640 周期均值/
P99/最大值为 **9.709/12.732/14.535 ms**，三工况 N=32 共 3114 周期严格低于 15 ms。
这是离线有限观测，产品和 `realtime.py` 默认不变，不是最坏执行时间或柜控发送界。
当前源码须使用新的配套产品 ABI；复现见 [环境场 §26](../../../docs/environment_bspline.md#26-15-ms-最大周期目标内点初始化与编译对照2026-11-03)，
数据见 [合并汇总](validation_summary_sub15_initialization.json)、[余量反例](validation_summary_sub15_margin.json)、
[LTO 对照](validation_summary_sub15_lto.json) 和 [重放汇总](qp_replay_sub15_initialization_summary.json)。
源码、构建、测试与所选样本的最终核对见 [一致性清单](validation_manifest_sub15.json)。

新模型的预测球心在旧场范围中发生过越界拒绝，已使用同一静态几何的
[扩展查询域](../c12a_expanded/README.md)重新绑定。原区域的控制系数逐项保留，
扩展区域重新采样和审计，没有外推或 MORA 环境查询回退。

以下 `*_accelerated.json` 的数值与测试计数对应较早的 §18 阶段，后续各轮记录分别保留。

- [清单](manifest.json)、[44,254 点绑定验证](binding_validation.json)。
- [当前约束审计](candidate_filter_validation_accelerated.json)：环境最近三条、780 个自碰撞组最小值穷举对照、净空接口、共享/独立内核及关节梯度。
- [五阶段闭环对照](runtime_acceleration_profile_accelerated.json)：三类任务、N=16/32、两轮交替顺序，共 60 次运行。
- [新 MORA/SHUA 自碰撞对照](runtime_self_profile_accelerated.json)：原目标、两时域、两轮，共 8 次运行。
- [当前内核检查](shua_kernel_checks_accelerated.json)、[当前验证汇总](validation_summary_accelerated.json)。
- [自碰撞审计](self_collision_validation.json)：12 组启用配对、65 构型、全部球对穷举与 SHUA 对照。
- [旧结果清理](cleanup.json)、[机器人球模型](../../sphere_models/c12a_10mm/README.md)。
- [算法与复现](../../../docs/environment_bspline.md#18-四项加速实施与分阶段对照2026-10-31)。

每个预测采样位置最多 **18 条环境行**（每连杆最近三条），12 组自碰撞配对各一条，
合计 **30 条硬约束**。三个环境球和每组自碰撞的代表球对均随位置重新选择。
自碰撞容量不足拒绝，候选重新查询全部运动球的环境最小值和全部组的自碰撞最小值。
`realtime.py` 原 MORA 对照仍使用 200 条共享容量，默认产品链路未接入本独立模型。

精确目标处球/修正场净空约 **40.222094 mm**，相对 30 mm 阈值余量约 **10.222094 mm**。
几何抽样、QP 接受和周期统计均不构成连续时间碰撞自由、递归可行性或实时最坏耗时证明。

262 项 C++、118 项 Python、37 项离线测试、14 项内核检查和 68 次闭环通过；
另有一项可选 Agilebot Python SDK 对照跳过。提交状态的原几何 1 ms 抽样均在 10 µm 容差内。
阶段对照所有运行的在线 MORA 环境和自碰撞距离调用均为零。
原目标 N=16/32 整周期均值由 **31.463/64.590 ms** 降至 **9.283/19.026 ms**，
最终 P99 为 **12.466/23.078 ms**。N=16 两轮 242 个周期未超过 16 ms，N=32 有 182/202 个周期超过，
仍需继续优化；这些观测不构成实时最坏界。完整周期包括 MIR、几何、QP 和候选验证，
不含独立原几何抽样审计、柜端填充和发送。提前接受改变了每周期优化精度，不宣称与原流程完全等价。

新外层配置下，原目标 SHUA 组比 MORA 自碰撞组完整周期均值下降约 6.13%/9.94%；
两组自碰撞几何模型不同，该结果不代表孤立内核的通用排序。

四项加速之前的 SHUA 测量保留为历史基线：
[约束审计](candidate_filter_validation_shua.json)、[自碰撞后端对照](runtime_self_profile_shua.json)、
[内核检查](shua_kernel_checks.json)、[当时汇总](validation_summary_shua.json)。

此前四行环境约束与 MORA 自碰撞的测量保留为本模型的历史基线：
[约束审计](candidate_filter_validation_per_link.json)、[闭环对照](runtime_comparison_per_link.json)、
[保持复测](runtime_profile_per_link.json)、[当时汇总](validation_summary.json)。
这些报告使用 32 行容量，与当前 30 行/SHUA 配置不同，不应当作当前运行结果。


当前恢复、工作集反馈和停车延续审计见 [环境场文档 §19](../../../docs/environment_bspline.md#19-硬约束恢复违反身份反馈与延续审计2026-10-31)
与 `validation_summary_recovery.json`。代码/闭环验证与停车候选通过率分别报告；停车候选未全部通过，
这些候选未执行，也不代表柜控二类停止轨迹。此前 `*_accelerated.json` 是四项加速阶段的历史测量。

本轮原生求解器与场查询实验见 [§20](../../../docs/environment_bspline.md#20-求解器与场查询加速实验2026-10-31)：
[约束与融合审计](candidate_filter_validation_solver_kernels.json)、
[八配置原目标对照](runtime_solver_profile_solver_kernels.json)、
[其他工况验证](runtime_acceleration_profile_solver_kernels.json)、
[验证汇总](validation_summary_solver_kernels.json)。40 次闭环均通过提交段原几何 1 ms 抽样。
融合配置 N=16/32 均值为 9.163/18.741 ms，观测收益 2.64%/0.94%，仍没有 16 ms 最坏界。
部分凝聚和身份匹配对偶初始化作为可选实验保留，默认关闭；未修复之前的停车候选限制。
旧 `*_accelerated.json` 与 `*_recovery.json` 继续作为对应阶段的历史记录。
