# C12A 静态环境 B 样条试验资产

旧 667 球资产与生成缓存已清理。本目录保留场系数清单和历史实验报告，
不表示当前 456 球模型已接入或通过这些验证。原清单及报告的模型哈希保持不变；
456 球的新绑定与验证已单独保存在 [c12a_456_30mm](../c12a_456_30mm/README.md)，原目录报告的哈希未改。

从当前 MORA 场景导出 5 个静态设备、56 个声明凸块，构建 2 mm 有符号三次 B 样条场。
它与 667 球的 C12A 本体资产配套，已接入独立 C++ HPIPM 对照程序。
产品默认与 `realtime.py` 仍使用原 MORA 几何查询。
当前纯替代实验在线只查球＋样条环境模型，保留 MORA 运动学和自碰撞。
运行时修正默认 **0.1 mm**；封存资产的 2.001 mm 全域下界/覆盖报告保留其原参数，
不作为 0.1 mm 的全域认证。当前配置与重跑见技术说明 §12。
原目标、25% 位移附加任务和近障碍保持任务分别测试；原目标的保守几何冲突没有通过回退隐藏。
历史混合接法的负收益记录保留在技术说明 §9，单线程单最小值结果见 §10，
当前八线程与逐预测位置最近四条约束见 §11。

- [manifest.json](manifest.json)：来源哈希、MORA 世界变换、查询区域、网格、外部源码及系数身份。
- [validation.json](validation.json)：55,935 点的距离检查、梯度差分、域外拒绝和单线程计时。
- [geometry_error.json](geometry_error.json)：修正场的零等值面外凸与自适应实体覆盖检查。
- [geometry_preview.html](geometry_preview.html)：可旋转的原环境、零等值面点云和最坏外凸位置。
- [candidate_filter_validation_pure.json](candidate_filter_validation_pure.json)：逐球全枚举、分组最小值与梯度、域外拒绝检查。
- [runtime_comparison_pure.json](runtime_comparison_pure.json)：历史单线程纯替代实验，含相同容量 MORA 控制组及在线查询计数。
- [candidate_filter_validation_parallel.json](candidate_filter_validation_parallel.json)：最近四条与全枚举、串行与八线程环境行一致性、任务失败后恢复检查。
- [runtime_comparison_parallel.json](runtime_comparison_parallel.json)：八线程、每连杆四条、32 行容量的完整周期对照。
- [runtime_comparison_serial4.json](runtime_comparison_serial4.json)：相同四条策略、32 行容量的单线程控制组。
- [thread_scaling_summary.json](thread_scaling_summary.json)：1/2/4/8 线程及八线程复测的汇总、原报告哈希与提交状态一致性检查。
- [goal_geometry_attribution.json](goal_geometry_attribution.json)：原精确目标处的球化、原始样条插值和统一保守修正分项，含最危险球与环境凸块。
- [positive_clearance_bound_analysis.json](positive_clearance_bound_analysis.json)：参数调整前的正安全间距理想阈值推导与有限点交叉检查。
- [candidate_filter_validation_shift_0p1mm.json](candidate_filter_validation_shift_0p1mm.json)：0.1 mm 修正下的筛选、梯度、最近四条和并发审计。
- [runtime_comparison_shift_0p1mm.json](runtime_comparison_shift_0p1mm.json)：0.1 mm 修正、八线程与最近四条的九组运行和实际拒绝记录。
- [positive_clearance_validation_shift_0p1mm.json](positive_clearance_validation_shift_0p1mm.json)：正间距采样交叉检查，以及过小、非有限和审计参数不匹配的拒绝验证。
- [goal_geometry_attribution_shift_0p1mm.json](goal_geometry_attribution_shift_0p1mm.json)：0.1 mm 当前配置的目标净空分项，运行时屏障约 −6.037 mm。
- [candidate_filter_validation.json](candidate_filter_validation.json)：历史混合实现的球行筛选与域外回退检查。
- [runtime_comparison.json](runtime_comparison.json)：历史混合实现的完整周期及配对计时。
- [refinement_sensitivity_2mm.json](refinement_sensitivity_2mm.json)：缩小近障碍原几何查询范围后的拒绝案例与完整轨迹。
- [技术说明与复现](../../../docs/environment_bspline.md)：场的定义、2.001 mm 下移依据、适用边界和独立实验入口。

世界坐标查询区域为 `[-0.72, -0.26, -0.02]` 至 `[0.12, 1.07, 1.10]` m，
只覆盖本次离线试验范围。当前独立 MPC 实验在域外拒绝，不使用 MORA 环境回退；
不表示完整机器人工作域。
原始样条不是保守距离下界，数值检查也不是连续域区间认证。
减去 2.001 mm 后，当前零等值面最大观测外凸约 **2.847 mm**；实体覆盖复核的内凹数值上界为 **0 mm**。
外凸观测值不是已认证的全局最大值。

约 1.192 GiB 的 float64 系数文件保存在仓库忽略目录
`build-deps/environment-bspline/fields/a9cab85aa0f10f196a33/controls.float64.bin`。
仓库仅保存清单和验证报告，重建方式见技术说明。
