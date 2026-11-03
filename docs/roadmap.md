# 系统实施路线图与功能完备度审计

## 摘要

**静态轨迹显示修复（2026-11-03）**：`scene_viz --path` 将密集采样绘制为单个 TCP
连续折线，避免独立短线段的小尺寸图元剔除；上下键同步切换可见路径和机器人路径。
新增 `--trace-overlay` 显式穿透显示被机台遮挡的线条，普通路径支持 `--seek`。
控制求解与碰撞判定不变，见 [回放说明](technical.md#101-静态轨迹的三维回放)。

**15 ms 最大周期实验（2026-11-03）**：在独立球/B 样条组中新增原生 HPIPM 初始互补乘积与
原/对偶步长选项，默认保留原行为。选择 `mu0=0.1`、分离步长，保持原 5 mm 初选余量、
硬行及完整候选验收。同轮原目标 N=32 各 2640 周期，基线均值/P99/最大值
**10.499/14.320/26.982 ms**，组合 **9.709/12.732/14.535 ms**，≥15 ms 次数 **11→0**。
所选三工况 N=32 共 36 次闭环、3114 周期全部低于 15 ms；N=16 纳入后共 3672 周期。
仅 0.01 初始值曾达到 19.716 ms，缩小行选择余量和 LTO 也未成为最终配置。新 ABI 的
144 次闭环/12006 周期均通过原几何 1 ms 抽样；284 项 C++、125 项 Python 及五项汇总
检查通过。原默认与 `realtime.py` 不改，未建立最坏执行时间界。
见 [环境场 §26](environment_bspline.md#26-15-ms-最大周期目标内点初始化与编译对照2026-11-03)、
[预测几何 §17](prediction_geometry.md#17-内点初始化与原对偶步长实验2026-11-03) 和
[研究依据](max_latency_strategy_research.md#8-将观测最大值目标进一步降至-15-ms2026-11-03)。

**空间雅可比前缀与动力学初选（2026-11-03）**：独立球/B 样条组先比较调用方参与、固定
选择缓冲和低命中缓存准入，未见共同最大值收益；随后实现同姿态空间雅可比前缀共享和
原生 HPIPM 二次代价辅助初选。含显式开关普通用法的四序列合并，原目标 N=32 每组
2640 周期，基线均值/P99/最大值 **10.238/15.338/17.512 ms**，组合
**10.685/14.481/15.551 ms**，超过 16 ms 次数 **4→0**；短程/近障碍保持的组合最大值为
**10.493/1.786 ms**。仅前缀共享曾达到 16.075 ms，N=16 也有 P99 回退，故以组合做可选
研究，原默认不改。组合三工况 N=32 共 36 次闭环、3114 周期均低于 16 ms，仍不构成
最坏执行时间或柜控发送界。282 项 C++、124 项 Python、500 姿态 SDK 雅可比/有限差分和
完整候选/原几何检查通过。见 [环境场 §25](environment_bspline.md#25-调用线程参与与固定选择缓冲实验2026-11-02)、
[预测几何 §16](prediction_geometry.md#16-动力学二次代价辅助的硬行初选2026-11-03) 和
[多方向研究](max_latency_strategy_research.md)。

**最大耗时专项（2026-11-02）**：独立组新增按任务完成结束几何批次、线程缺页/上下文切换
诊断及参考位置辅助的原生 HPIPM 硬行初选。第一阶段宽初选、全量行与 6/7/8 线程没有一致
最大值收益；参考组合在第二阶段原目标 N=32 每组 2310 个周期中，将补解 **168→0**、
P99 **15.107→14.244 ms**、超过 16 ms 次数 **10→2**，但均值 **10.037→10.637 ms**，
最大值 **26.173→26.184 ms**，仍未确认整周期最大耗时下降。保留可选配置，不改原默认。
全轮 213 次闭环、21720 个周期通过原几何 1 ms 审计，硬行及候选覆盖不减；281 项 C++、
123 项 Python、37 项离线与 5 项子测试及几何/并发检查通过。ThreadSanitizer 因本机环境
无法启动，未记为通过。见 [环境场 §24](environment_bspline.md#24-降低最大耗时批次完成条件与-qp-补解2026-11-02)
及 [预测几何 §15](prediction_geometry.md#15-参考位置辅助的硬行初选2026-11-02)。

**查询开销与线程尾部（2026-11-02）**：独立球/B 样条组接入部分排序、可选 AVX2 系数打包、
查询线程亲和性及逐周期 CPU/墙钟分项。六配置/双时域/三工况 108 次闭环与原目标 N=32
十轮交替复测 30 次均通过；命令轨迹与同轮基线逐点一致，原几何提交段 1 ms 抽样未见
超容差欠量。移动任务可选部分排序＋向量打包：十轮原目标 N=32 均值 **10.592→10.166 ms**，
约下降 **4.02%**，P99 **15.200 ms**；仍有 **2/1100** 个周期超过 16 ms，最大 **23.364 ms**。
超时比例未下降，观测最大值反而更大；未达到每周期 16 ms。绑定不推荐，所有新增选项
默认关闭，原对照和硬约束不改。当前频率快照与上一轮不同，只能同轮配对比较。
见 [环境场 §23](environment_bspline.md#23-环境选择系数打包与线程尾部实验2026-11-02)。

**N=32 加速实施（2026-10-31）**：接入原生 HPIPM 受限行集、全行扫描/违规增行及可选最优性
椭球；独立环境场支持跨姿态下界剪枝，八线程池支持动态小块领取及逐线程时间统计。
162 次三工况/双时域闭环均到达，提交段原几何 1 ms 抽样未见超容差欠量。
建议融合查询＋可达筛选＋受限行集＋动态两任务小块：原目标 N=16/32 均值
**6.950/13.795 ms**；N=32 较本轮静态基线下降约 **20.7%**。
但其 P99 **22.665 ms**、最大 **32.999 ms**，仍有 **45/330** 个周期超过 16 ms，未达稳定实时。
最优性与场下界复用未显示共同净收益，均保持可选关闭；库新增开关默认关闭，原对照不改。
新旧依赖各 279 项 C++、122 项 Python、37 项离线工具及几何内核核验通过。
见 [预测几何 §14](prediction_geometry.md#14-原生硬行的受限行集与最优性筛选2026-10-31)、
[环境场 §22](environment_bspline.md#22-受限硬行跨姿态场下界与动态几何池2026-10-31)。

**N=32、16 ms 后续研究（2026-10-31）**：完成新一轮主文献检索和冻结 QP 离线试探。
按初值仿射净空 ≤5 mm 初选行，原目标 106/114 个子问题解通过全部原行，实际安装几何行
均值约 1046→85。计入筛选、扫描及未通过样本的配对全量 QP 耗时，算术均值节省约
1.560 ms，但该估算 QP 路径 P99 由约 7.80 增至 10.44 ms，恢复问题不适合盲试子集。
这不是新闭环计时，也没有接入在线算法。下一轮优先违规增行/最优性筛选、跨姿态有效下界
和线程尾部定位；原硬约束、候选覆盖和对照配置保持不变。见
[N=32 加速研究](n32_acceleration_research.md)。

**同输入 QP 与可达范围筛选（2026-10-31）**：增加有界离线捕获/精确初态重放、独立固定版本
HPIPM/BLASFEO、可选 level 3、等价状态缩放、动力学外包区间冗余行筛选和单次场查询支撑复用。
新旧依赖各完成 72 次闭环，共 144 次到达，提交段的原几何 1 ms 抽样均未见超容差欠量；
另重放原半凝聚触发恢复的 105 个 QP。可达筛选无新增失败，保留硬行及完整候选覆盖。
建议共同配置为新版依赖＋融合查询＋筛选：原目标 N=16/32 均值 **8.307/17.344 ms**，
较本轮旧依赖融合基线观测下降 **8.96%/6.88%**。N=32 P99 为 **22.398 ms**，仍超 16 ms。
level 3 和状态缩放在 N=32 有迭代失败，支撑复用收益不稳定，均不默认启用；新增库开关
全部默认关闭，原 `realtime.py` 对照保持不变。两依赖构建各通过 275 项 C++；另有
121 项 Python、37 项离线测试及融合/SHUA 内核检查通过（可选 Python SDK 对照跳过）。
跨姿态距离证书、远端输入分组和准备/反馈拆分尚未实施，停车延续限制未解决。
实现与完整范围见 [预测几何 §13](prediction_geometry.md#13-同输入重放状态缩放与可达范围筛选2026-10-31)、
[环境场 §21](environment_bspline.md#21-同输入-qp-与查询支撑复用实验2026-10-31)。

**原生求解器与场查询实验（2026-10-31）**：修正 Riccati 条件为本次实际阶段 Hessian，
独立场查询合并最小值和最近三条选择，并支持纯值候选复核；原生部分凝聚与按约束身份的
对偶初始化提供可选开关。32 次原目标交替闭环及 8 次其他工况均完成，原几何提交段 1 ms
采样均在容差内。原目标融合配置 N=16/32 均值 **9.163/18.741 ms**，较本次经典算法与原查询
对照观测下降 **2.64%/0.94%**；两次重复不能证明稳定提速。凝聚和对偶初始化没有净收益，
保持关闭；N=32 半凝聚还触发硬投影恢复，不能把其不同闭环轨迹当同一 QP 速度对比。
N=32 仍超过 16 ms，原对照与安全距离不变，停车延续限制未解决。见
[环境场 §20](environment_bspline.md#20-求解器与场查询加速实验2026-10-31)、
[预测几何 §12](prediction_geometry.md#12-原生-hpipm-的结构加速选项2026-10-31)。


**原生预测路径恢复与延续审计（2026-10-31）**：QP 失败按盒冲突、迭代上限、最小步长及
数值/模型错误分类，不再统一缩小信赖域；独立组启用至多一次无松弛的冷启动硬约束恢复。
候选环境违反身份按预测采样位置反馈到下一次线性化，每连杆仍最多三行，容量不足明确拒绝。
另提供未执行预测尾段及 MIR 到静止轨迹的 1 ms 离线审计，不改变柜控停止流程或加入运行时
制动否决。恢复目标与跟踪目标分开，恢复结果仍需完整几何与解析运动学检查。
原目标 N=16/32 周期均值 9.545/18.821 ms；N=16 有 3/242 次超过 16 ms，不构成硬实时界。
八个抽取状态的预测尾段均通过，但十六条 MIR 同位置到静止候选中五条未通过净空审计；
它们未被执行，不代表柜控实际停止轨迹。完整结果见 [环境场 §19](environment_bspline.md#19-硬约束恢复违反身份反馈与延续审计2026-10-31)。
实现、配置与边界见 [预测几何 §11](prediction_geometry.md#11-失败分类硬约束恢复与约束工作集2026-10-31)。


**独立 SHUA 组四项加速完成（2026-10-31）**：最终候选改查全量净空，分组线性化共享一次球心和
包围树更新，启用首个通过既有接受条件的候选提前结束，并在预分配内存中压缩 HPIPM 实际行维度。
每位置 18 条环境行＋12 条自碰撞行的规则、完整候选覆盖和硬约束保留，库的提前接受与压缩选项默认关闭。
同程序五阶段 60 次闭环及新 MORA/SHUA 对照 8 次均通过；262 项 C++、118 项 Python、
37 项离线测试及 14 项内核检查通过，另有一项可选 Python SDK 对照跳过。
原目标 N=16/32 整周期均值由 **31.463/64.590 ms** 降至 **9.283/19.026 ms**，
最终 P99 为 **12.466/23.078 ms**，原几何 1 ms 抽样均在容差内。
N=32 移动任务仍超过 16 ms；观测计时不构成最坏界。相同新外层配置下，SHUA 组较 MORA 自碰撞组
周期均值下降 6.13%/9.94%，两组自碰撞几何不同，不代表孤立内核通用排序。
原 `realtime.py` 对照和产品默认值未改，没有硬件发送。见
[环境场 §18](environment_bspline.md#18-四项加速实施与分阶段对照2026-10-31)。

**SHUA 自碰撞与环境三行接入时的基线（2026-10-31）**：606 球模型的 12 组启用连杆配对
各输出一条完整组最小距离硬约束；环境改为每个连杆最多三条，每预测采样位置容量为 **18＋12＝30 行**。
每个位置重新选取环境球和自碰撞代表球对，候选检查覆盖全体运动球和全部启用配对。
默认八个外层线程，各 SHUA 上下文单线程；在线 MORA 只提供场景及运动学，原凸块距离在计时外审计。
780 次组最小值穷举对照、梯度差分、37 项离线测试和 7 项内核检查通过，24 次交替闭环全部到达，
提交轨迹原几何 1 ms 抽样均在容差内。SHUA 完整周期原目标 N=16/32 为 **31.443/64.525 ms**，
较同场三行环境约束的 MORA 自碰撞组慢 25.26%/16.86%；每组查询的当前实现未带来移动任务加速。
原 `realtime.py` 对照、产品默认值与机器人传输未改。
当前配置、模型限制与证据见 [环境场 §17](environment_bspline.md#17-shua-自碰撞与每连杆三条环境行2026-10-31)。

**逐连杆球模型预算已实施并覆盖旧结果（2026-10-31）**：link3 最大外凸预算 8 mm、link5 为 4 mm，
其余连杆保持 10 mm。当前模型为 **606 球**（link3 152、link5 126、其余 328），
233,553 个自适应空间盒的实体覆盖检查未决为零，逐连杆内凹数值上界为零，
另有 170,336 个保留探针和 37 项离线测试通过。原 456 球资产与绑定已覆盖、未保留副本。
12 组启用自碰撞配对在 65 个插值构型中的最小球距由约 0.195 mm 提高到 **6.529 mm**；
当时 SHUA 仅作离线审计，在线自碰撞使用 MORA，现已由上条独立组接入替代。新预测球心曾超出旧场域，已为同一几何扩展有限查询域，
保留原区域全部控制系数并完成新场的点、实体覆盖与等值面审计，域外仍拒绝。
N=16/32 的六组样条闭环及四组保持复测完成，计时内 MORA 环境查询为零，提交状态的原几何
1 ms 抽样审计均在容差内。原目标整周期均值 **26.086/57.617 ms**，仍超过 16 ms；
原 MORA 对照的一次拒绝和个别采样净空欠量保留在报告中。没有硬件发送。
当前入口、范围及复现见 [球模型 §10](c12a_sphere_model.md#10-逐连杆误差预算与覆盖替换2026-10-31)
和 [环境场 §16](environment_bspline.md#16-逐连杆误差预算与重新绑定2026-10-31)。

**MORA 自碰撞共享计算优化（2026-10-31）**：独立球/B 样条组启用同构型 FK、世界原点雅可比共享、
固定对象映射和有界的精确构型自碰撞结果缓存；MORA 原凸块、自碰撞配对及 1 mm 安全距离保持不变。
库默认关闭新工作区，独立对照可用开关恢复原路径。SDK 的位姿数组须清空内容后再用于新构型，
已有独立原查询对照的移动构型回归。258 项 C++、117 项 Python 和 35 项离线测试通过。
同程序交替模式共 32 组闭环运行通过，轨迹最大位置差为零，原几何采样审计均在容差内。
原目标 N=16/32 完整周期两轮均值由 25.792/55.570 ms 变为 25.237/55.011 ms，观测下降 2.15%/1.01%。
收益较小，短任务有轮次波动，仍未达到 16 ms，也不宣称稳定通用加速。
配置、SDK 数值差与完整证据见 [environment_bspline.md §15](environment_bspline.md#15-共享-mora-运动学与自碰撞结果复用2026-10-31)。

**环境安全距离改为 30 mm（2026-10-31）**：示例 `realtime.py::SAFE` 改为 0.030 m，
覆盖环境 CBF、RRT 裕量与可视化；独立球/B 样条组及其 MORA 对照、离线审计读取同一值。
整个预测时域的结点与段内采样统一 30 mm，自碰撞 1 mm、场修正 0.1 mm 和原场系数保持不变。
当时绑定与报告位于 `assets/environment_fields/c12a_456_30mm/`；这些历史绑定现已由逐连杆版本覆盖。
34,504 点和几何约束审计、35 项离线测试及 N=16/32 六组闭环完成；样条组在线 MORA 环境
查询为零，提交状态的 1 ms 原几何抽样审计均在容差内。精确目标的球/场模型净空余量
由 −6.407 mm 变为 **+5.593 mm**，运行仍使用 0.01 rad 到达判据。
附加运动周期均值为 18.356/39.134 ms，仍超过 16 ms；原 MORA 对照的个别采样欠量保留。
库的通用默认值和自碰撞配置未改，没有硬件发送。见 [environment_bspline.md §14](environment_bspline.md#14-环境安全距离设为-30-mm2026-10-31)。

**456 球重新绑定与验证（2026-10-31）**：独立球/B 样条实验改为按清单读取球数与数据偏移，
绑定新模型的 389 个运动球和 67 个固定球。原场系数及原场几何报告身份保持不变，
新清单、34,504 点距离/导数检查、约束与并行审计、六组 N=16/32 闭环报告单独保存。
最近四条与全枚举、串并行环境行一致，域外及过小场修正拒绝通过，35 项离线测试通过。
样条组在线 MORA 环境查询为零，提交轨迹的 1 ms 原几何抽样审计均在容差内。
附加移动任务完整周期均值约 18.215/38.016 ms，P99 约 21.529/44.084 ms，仍超过 16 ms 预算。
精确原目标仍有约 6.407 mm 模型净空欠量，运行的到达标志仅代表进入 0.01 rad 容差；
原 MORA 对照的采样净空欠量也如实保留。产品默认配置未改，没有硬件发送。
当前入口、局限与报告见 [environment_bspline.md §13](environment_bspline.md#13-456-球重新绑定与验证2026-10-31)。

**旧球模型结果清理（2026-10-31）**：仅保留新的 456 球导出资产与 `continuous-10mm`
生成缓存。已删除旧 667 球资产、2 mm 试验、早期分解与缩径缓存，共 266 个文件，
释放约 885 MiB；未保存副本。通用预览、覆盖/误差复核及 URDF 测试改为读取新资产。
B 样条系数与历史性能报告保留，其清单仍绑定已删除的旧模型；实验入口明确拒绝缺失的绑定，
清理时尚需新模型接入验证，现已由上条独立完成；未将旧计时用于新模型。产品在线配置未改。

**10 mm 外凸条件下直接最小化球数（2026-10-31）**：按用户要求停止球数过多的 2 mm 试验，
改为先给候选球分配不超过 10 mm 外凸预算的半径，再调用 ASD 原生整数集合覆盖与完整体积复核。
独立资产已导出 **456 球**（含固定底座 67 球、运动球 389 球），较旧 667 球减少 **31.63%**。
178,779 个自适应空间盒未决为零，最大外凸数值上界约 9.999 mm、内凹数值上界为零，
另有两组各 170,336 个探针及 32 项离线测试通过；未作区间算术认证，也未证明全局最少球数。
原关节目标的新球模型精确环境净空约 35.687 mm，当前 42 mm 阈值下仍不可接受；
本轮未替换在线模型、安全距离或场系数，未沿用原模型性能报告。
资产、算法和终点审计见 [c12a_sphere_model.md §9](c12a_sphere_model.md#9-在-10-mm-外凸约束下直接最小化球数)。

**球模型精度复核（历史，2026-10-31）**：当时的 667 球约 10 mm 的外凸预算不能匹配原目标约
0.970 mm 的剩余净空。新查询确认 link5 的 8 球和 link6 的 1 球未满足 42 mm 净空；
170,336 个源实体探针显示，固定球心缩径到 1 mm 外凸会留下约 7.968 mm 的漏包反例。
当时建议以完整覆盖和 0.5 mm 外凸为候选目标；后续按用户要求改为上方的 10 mm 最小球数方案；
本轮只增加离线复核与记录，未替换模型或改变运行配置。见 [c12a_sphere_model.md §7](c12a_sphere_model.md#7-面向紧间隙任务的精度复核2026-10-31)。

**运行时场修正 0.1 mm（2026-10-31）**：按显式配置将独立球/B 样条组的默认修正改为
0.1 mm，主查询、工作线程、约束筛选和候选验收统一读取 `field_shift_m`。
保留原始系数、球模型、42 mm 安全距离及封存资产的 2.001 mm 全域下界审计，
较小运行时修正使用正安全间距阈值解释，不宣称全域有符号距离下界。
请求/报告明确区分两种参数，旧审计不能用于新修正配置。
新参数的几何与并发审计、18 项离线测试及九组运行已完成；目标模型欠量降至约 6.037 mm，
仍未使精确目标可行。附加移动任务 N=16/32/64 均完成，整周期均值为
20.646/39.748/77.667 ms，未达到 16 ms 预算；保留冷启动和域外拒绝记录。
全部计时内原 MORA 环境查询为零，已提交采样的原几何审计未发现超过容差的净空欠量。
实现与重跑结果见 [environment_bspline.md §12](environment_bspline.md#12-运行时场修正设为-01-mm2026-10-31)。

**八线程与逐预测位置最近四条（2026-10-30）**：独立球/B 样条实验默认使用常驻 8 线程，
每个工作线程独占 MORA 场景、自碰撞索引及查询缓存，共享只读场。
每个结点和段内采样位置、每轮轨迹更新后分别选各连杆最近四个球的净空行，同一连杆复用一次
空间雅可比。HPIPM 每位置容量为 24 条环境＋8 条自碰撞行，超出预算拒绝；
全部球的最小净空验收继续保留，没有增加 slack 或在线 MORA 环境复核。
相同 4 条策略、32 行容量下，附加移动任务 N=16/32/64 的单线程均值为
26.037/54.048/106.105 ms，8 线程为 15.954/33.053/64.758 ms，约快 1.63–1.64 倍；
提交轨迹相同，但 N=16 的 P99 为 19.074 ms，尚未稳定满足 16 ms 预算。
N=32 线程扫描中，2/4 线程均值为 35.899/30.230 ms，4 线程优于本轮 8 线程，
因此线程数可配置，不能把 8 当作通用最佳值。
静止任务仍慢于同容量 MORA；长时域冷启动仍有拒绝。原精确目标的球场净空冲突仍存在，
N=32 在 0.01 rad 的到达阈值内结束不能当作精确目标已经可行。
最近四条与全枚举、串行/并行环境行一致性、批次失败恢复和运行时验收回归已验证；
独立 MORA 自碰撞结果的数值差另行记录。C++ 256、Python 117、离线几何 17 项通过。
入口、实测与边界见 [environment_bspline.md §11](environment_bspline.md#11-八线程与逐位置最近四条约束)。

**B 样条直接替代在线环境查询（2026-10-30，单线程阶段）**：独立 C++ 实验显式选择
`PredictionGeometryValidation::kProvider`，初态与候选验收都使用球＋修正样条；
移除近障碍 MORA 环境查询、原几何最终验收与原路径重求解，域外明确拒绝。
原 MORA 环境检查改为计时区间外的离线审计，自碰撞与运动学保留 MORA。
每连杆以全体球的精确最小净空定义硬约束，每个位姿最多 6 条环境行，
候选重新检查全组最小值，没有 slack。新增查询计数断言，计时内全场 MORA 调用必须为零。
原对照保留 200 行容量，实验组配置 64 行，并增加同为 64 行的 MORA 控制组以区分收益。
修复仅自碰撞索引后切回原全场索引在固定构型中漏报的问题；离线审计使用独立 MORA 场景。
原目标与显式 25% 位移附加任务分开测试，保留 42 mm 安全距离和现有几何近似。
附加运动任务 N=16/32/64 完整周期均值为 33.196/67.900/143.399 ms，
相对原 200 行配置约快 1.86/2.35/2.64 倍；同为 64 行时 N=16 略慢，N=32/64 均值仅小幅改善。
主要收益来自容量缩小，N=64 的样条组 P99 不优于同容量 MORA；保持任务同容量 MORA 更快。
纯替代组计时内全场 MORA 查询为零，原目标仍拒绝，附加运动任务未满足 16 ms 预算。
C++ 254 项、Python 117 项及离线几何 17 项通过；1 项可选 Python SDK 测试跳过。
默认产品与 `realtime.py` 几何入口保持不变；详见 [environment_bspline.md §10](environment_bspline.md#10-当前纯替代链路2026-10-30)。

**球约束筛选与独立 HPIPM 对照（2026-10-30）**：在独立 C++ 工具中接入 577 个运动球的
静态样条查询，复用原距离比较项目的 SIMD 下界和解析梯度。完整支撑粗块的距离/导数界
结合本轮位置变化范围筛除冗余仿射行；65 个构型、4 组变化范围共检查 150,020 条球行，
省略 84.89%，逐条对照未发现误删。近障碍及有限域外整个位姿使用原 MORA，
自碰撞保留原机器人几何，最终候选仍逐点经过原 MORA 验收。
已完成的原查询仅在姿态、场景版本、覆盖和数值检查一致时复用。
产品默认与 `realtime.py` 未切换几何入口；当前实验只覆盖无工具单臂静态场景。
N=16 / 32 两组闭环均到达目标，样条组平均 105.332 / 242.449 ms，
原组 92.200 / 224.956 ms，当前未获得整周期提速，也未满足 16 ms 预算。
约 85% 的预测位姿仍查原 MORA，球约束增加了安装行数。
配对初始化仍有拒绝，1 ms 审计仍有微米量级的安全距离欠量，不能声称连续安全。
C++ 251 项、Python 117 项及离线几何 17 项通过；1 项可选 Python SDK 测试跳过。
历史混合结果见 [environment_bspline.md §9](environment_bspline.md#9-历史混合接法与-hpipm-对照结果)。

**静态环境离线 B 样条试验（2026-10-29）**：从真实 MORA 快照导出 5 个静态设备、
56 个声明凸块，复用相邻距离比较项目构建 2 mm 有符号三次样条场，有限查询区域的系数约 1.192 GiB。
55,935 个点对照逐凸体距离，原始场最大高估约 0.907 mm、低估约 1.079 mm；
减去 2.001 mm 后抽样未观察到高估，梯度差分与域外拒绝检查通过。
667 球单线程距离与空间梯度查询均值约 0.410 ms、P99 约 0.549 ms，不含 FK、QP 或 MORA。
N=16、每段 4 个查询位置时，全枚举单轮曾估计约 26.2 ms；后续筛选和完整周期实验见上条。
样条资产未覆盖完整工作域、工具、自碰撞或动态场景，也没有连续域误差认证。
范围、公式、实测口径与复现见 [environment_bspline.md](environment_bspline.md)。
几何验收已补齐：修正场 671,238 个零等值面点的最大观测外凸约 **2.847 mm**，
24 个最坏局部区域细化至 0.25 mm；自适应检查与查询区域相交的 18 个源凸块，
访问约 264 万空间盒，未决为零，内凹数值上界 **0 mm**。
外凸仍是观测下界，未认证全域最大值；几何报告与交互预览见上述文档 §6.2。

**C12A 本体离线球资产（2026-10-29）**：复用相邻几何比较项目的 ASD，
从当前 URDF 声明的 11 个凸块生成 7 连杆、952 球的候选集，再按连杆集合覆盖精简至
**667 球（减少 29.94%）**；随后缩小其中 68 球的半径，保留全部球心与球数。
当前最大外凸约 **9.999 mm**，满足不超过 10 mm 的目标；内凹在覆盖数值复核中为零。
保留源哈希和连杆局部坐标，按连杆采用 0.5 / 0.75 / 1 mm 网格复核实体覆盖，附 URDF/CSV 与交互预览。
最终 7497 万格点及 39,130 个独立探针通过覆盖检查。
不含挂载工具，不是已证明最少球数或外扩误差证书，尚未替换在线 MORA 查询。
范围、坐标检查与重建见 [c12a_sphere_model.md](c12a_sphere_model.md)。

**原生 HPIPM 与预测几何重构（2026-10-29）**：新增不消去未来状态的 OCP-QP，
每个预测结点和每段内部采样点独立查询 MORA 接触，以阶段状态/输入硬不等式处理。
新路径采用信赖域及实际/预测下降比较，真实几何复核后才 prepare；不使用
旧 Safety/Decay、共享 slack 或冻结初态制动裕度。查询覆盖不足、已知外生运动、
求解/验收失败及超预算均拒绝，不提交命令。内层收敛与外层收敛分别报告。
库默认 PIQP 保留，`realtime.py --backend hpipm` 默认使用新路径。
目前仅验证静态快照、恒等坐标映射；没有连续几何安全或递归可行性证明，
没有实机验证。完整问题与测量见 [prediction_geometry.md](prediction_geometry.md)。
同时修复旧 SCP 首步 Decay 重锚时必须保留实际初态屏障值的问题。

**CBF 默认结点配置**：库 API 默认为 Safety ALL / hard FIRST / stoppable NONE / margin AFTER_FIRST；Decay FIRST / hard NONE / margin ALL。CBF 总开关仍默认关闭，全部软约束实验需要显式设 Safety hard_knots=NONE；示例脚本可在默认值上覆盖实验。

**CBF 结点选择重构（2026-10）**：Safety / Decay 使用嵌套配置，用统一 `KnotSelection::{None,First,AfterFirst,All}` 选择作用结点、硬结点和初始制动裕度结点；每接触的软行共用一个 slack，罚权重位于 `cbf.slack`，硬行各自不接 slack。Stoppable 归入 Safety，delay margin 从新 API 删除。实现与边界见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

**MIR 1.4 realtime 适配（2026-10）**：内部目标参考和 `MirRealtimeSource` 默认使用 Optimized，目标预测配置改为 `look_ahead_time=0.1 s`、`adaptive_horizon=true`、`max_iterations=8`；增加 Predictive（Kalman）模式。CMake 要求 MIR ≥ 1.4；Python 与示例同步，DIRECT 映射为 Fast + 零预测时间并关闭自适应。MPC 的 N+1 解析采样继续由 control period 与 horizon 决定。迁移见 [psf.md](psf.md) §2。

**连杆碰撞改为 `kMixGroup`（2026-10）**：臂与 MRMP 一样按 URDF 的每个 `<convex>` 块装载，不再读 `<convex_hull>` 单壳。工具与静态障碍本来就用声明的凸块。

**几何硬约束与软预测裕度分离（2026-10）**：原 `STEP1_EXACT_HARD` 对应的首步安全行使用未扣制动距离的几何线性化锚点，远期软安全行与衰减行保留制动裕度；SCP 与软最小聚合同步保存两套线性化数据。首步硬约束下界不再临时截断，不可行的候选仍被拒绝。SCP 每个结点查询一次，已有 `pair_key` 的约束按同一接触对更新锚点。

**CBF 策略收敛与旧滤波方案清理（2026-10）**：首步硬/全硬/全软改由 `safety.hard_knots` / `decay.hard_knots` 位置选择表达（旧 `CbfConfig::safety_policy` 枚举已删除）。首个预测 safety 行不带 slack，远期 safety 与 decay 行保留 slack；删除独立 `OneStepSafetyFilter`、其 `BrakeProfile` 依赖与专用测试。运行时只有一个 MPC QP。首步线性化硬行不等于已证明的可停不变集或连续几何安全保证；详见 [collision_avoidance_cbf.md](collision_avoidance_cbf.md)。

**外部运动专项跟进**：非受控附属工具保留 mount-link 元数据并接入外生速度投影；真实双臂间隙导数测试、统一 12 轴去重入口测试和 N=8 动态约束开关测试通过。附属工具专用场景验收仍待补齐。

**外生运动集成跟进**：预测屏障诊断与 SCP/外生位移保持一致；三个双臂 demo 路径接入同时间 q/v 快照，取消额外对臂位姿前推。单结点 safety/decay 动态接近回归通过。

**外生相对运动首版**：动态帧支持世界线/角速度，分实例外部机器人支持解析关节速度；CBF 裕度和 safety/decay 下界使用外生间隙导数，SCP 与 soft-min 同步传递。静态输入默认零速度。自动激活范围、速度过期与完整动态几何验收仍待完成，详见 [relative_motion_cbf.md](relative_motion_cbf.md)。

**外生运动开关**：`CbfConfig::enable_external_motion` 可独立关闭外生速度/位移项；制动裕度改由 Safety / Decay 各自的 `margin.brake_margin_knots` 控制，与该项解耦。

**参考与实验逻辑整理**：统一 MIR 诊断快照及有效标志，清理 reset/configure 生命周期；每周期只生成一次 Regulate 参考；同步 `prepareStep()` 成为主入口，bool 重载弃用；发送前失败不再重复写回未改变的 command。扫描组合一旦失败即终止并报告原因，不把部分双臂提交后的轨迹混入成功统计；区分 command–ball 与 command–nominal 状态误差。

**追球预测周期修正（2026-09-25）**：MIR 内部控制步长现在与参考采样周期一起设为控制周期，修复只设 sampling 导致预测仍乘默认 10 ms 的问题。追球误差按命令窗末时刻比较目标。新增低层 MIR 预测诊断与 `tools/probe_ball_prediction.py`；单窗 nominal 偏差小不能排除闭环相位偏差，见 experiments §8.19.1。

**参考时间契约统一**：内置 MIR 与外部窗口都包含样本 0 锚点，QP 首个未来结点和
误差诊断统一使用样本 1。外部窗口仅在成功 commit 后推进；内置 MIR 每周期重建，
不再参与外部窗口的过期/耗尽处理。清除异步参考遗留计数和未使用的 seed 时间，
重新配置或 reset 时清零 seed 序号诊断。详见 [psf.md](psf.md) §4。

**候选解验收（2026-09-22，开发中）**：新增共享 `safety::checkAnalyticState` /
`checkCubicSegment`；离线和发送路径统一比较容差，恒 jerk 段检查端点及内部
q/v 极值。MPC 对原始/裁剪后解计算物理单位行残差，并检查整段预测轨迹。
候选解验收与 solver 收敛标志分离。当前严格验收暴露了现有 CBF 闭环测试的
残差问题，尚未完成收敛修复，不能视为已通过全量回归的产品版本。
C++ 的 `captureFirstRejectedQp(true)` 可在 configure 后启用首个拒绝候选的
内存快照（诊断用途，有分配，无文件 I/O）；尚未捕获 solver 内部 warm-start
历史，也未完成同一失败 QP 的重放归因。详见 [technical.md](technical.md) §8.1。
软 CBF 已加入 jerk 裁剪后的松弛量修正：只增大松弛量以满足执行 jerk 对应的屏障约束，
不修改硬 q/v/a/j 约束；双臂 6d 默认 200 次迭代仍会因候选状态违反硬运动学上下界而拒绝。
这表示有限迭代候选未通过验收，不表示 soft CBF 使 QP 不可行；只要硬运动学
约束有可行点，非负无上界 slack 可以满足有限的 CBF 下界。

后置 jerk filter 已移除（C++ 配置、Python 绑定、低通/slew 逻辑和历史状态）。
运行时使用 MPC 返回的 jerk 计算解析状态，避免滤波改变已验证动作。

2026-09-21 hard-CBF 审计：`MPCSolver` 对 jerk 裁剪后的预测方案置零 slack 并复核
CBF 行，超过 10 μm 的残差返回失败，避免接受达到迭代上限后仍违反硬约束的候选解。
这不是持续可行性保证。
实验及原始 QP 独立可行性检查见 [experiments.md](experiments.md) §10。
`CbfConfig::safety.knots` / `decay.knots` 现已通过 C++ 和 Python
独立控制两类约束（旧平铺布尔开关已移除），供消融实验使用。
`decay.knots=ALL` 对应全预测时域相邻节点衰减实验；当前
500 mm / 24 行对照仍失败，高迭代预算明显超时，尚不是产品修复方案。

**配置入口收敛（2026-09）**：`MicroiMPCConfig` 只保留
`reference_strategy::{Regulate, Mir, ExternalWindow}` 一个选择器；
`reference_policy` 退化为 `runtime_status()` / `ControlStepResult` 的运行态诊断，
不再可配置。`mpc.reference_mode` 与外部窗口 mailbox 均由策略单向派生。

**目标闭环（2026-09）**：`updateTarget()` 发布最新目标；每个控制周期同步执行
MIR → 校验 → MPC/CBF，从已提交 command 接续，窗口固定为 horizon+1 个状态。
取消内部参考工作线程和异步进度补偿，MIR 纳入 16 ms 工作预算；详见
[psf.md](psf.md)。
低层 `MirRealtimeSource` 同样统一为 `horizon=N` → N+1 个解析状态，
删除实时源的 frame 上限配置、双采样分支和 command 起始状态裁剪。
新应用以 `reference_strategy` 选择 Regulate/MIR；`PositionMpc` 更名为 `MPCSolver`。
发送路径拆为 prepare/commit，移除发送层独立 MIR landing 覆盖。
接口、并发边界和迁移见 [psf.md](psf.md) §2–§3、§11。

**冗余清理（2026-09，历史记录）**：删除 `TrackConfig::enabled`，不再从
`mpc.reference_mode` 反推策略；独立 QP 保留 `ReferenceMode`。`ReferenceBuffer`
的位置读取直接复用状态样本，不再复制位置数组。清除不可达返回代码及只写的设定点缓存。

**PSF 无状态重构（2026-09）**：`ExecutionState` 执行状态机、`ControlMode` 兼容视图、
每窗 `StoppableBackup` 备刹校验、`TrackConfig` 的 deviation / backup 系列字段，
以及由此派生的 `FallbackBraking` / `Held` 轮转与重接续守卫全部删除。`computeStep()`
现在是无状态预测安全滤波器：CBF 行 + 四阶限幅盒是安全边界，`active_cbf` /
`nominal_error_rad` / `reference_age_s` 是纯诊断，参考缺失或过期时用 SGR 可停车
保持设定点停在当前 command。下文 §9 中依赖备刹协议与状态机的段落是 0.3.0 的
历史实施记录，不再是当前架构。

本路线图系统梳理 **MicroiMPC** 核心控制内核、动态参考执行架构、几何安全接口与底层传输栈的**开发进展、版本基线、待决需求与演进技术路径**。

详细算法推导见 [regulate.md](regulate.md)，环境与逆运动学扩展依赖见 [mora_todo.md](mora_todo.md)，实机通信规程见 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md)。

---

## 1. 核心运动控制流水线全景

系统遵循分层架构设计，支持两套正交的参考策略：
1. **静态目标控制（SGR: Stoppable-Goal Regulation）**：
   通过 `setGoal(q_g)` 设定远端目标，每个控制宏步（$16\,\mathrm{ms}$）基于关节加加速度物理饱和界，将设定点非线性投影至相空间可停车集合，预测时域末端强制收敛至静止状态 $(v_N, a_N) \to (0, 0)$；
2. **动态参考预测安全滤波（PSF）**：
   通过 `MirNominalSource`（静态参考）或 `MirRealtimeSource`（动态目标跟随）在慢速线程生成包含 $(q, v, a, j)$ 全状态时序的参考轨迹窗口（`NominalWindow`），由无锁单生产者-单消费者缓存输入。时域末端允许保持非零巡航速度，参考只进 QP 代价，安全由 CBF 行与四阶限幅盒保证；
3. **安全执行与求解内核**：
   两种模式共用同一套预测时域常加加速度二次规划（QP），在当前构型处计算带符号欧氏距离并构造离散控制屏障函数（CBF）约束行；底层发送层通过解析三次多项式重采样，向 Agilebot 控制柜稳定下发 $1\,\mathrm{ms}$ 连续轨迹流。

---

## 2. 功能完备度审计矩阵（已实现 vs. 待实现）

| 功能子系统 | 生产已就绪基线 (Implemented) | 演进中技术缺口 (Roadmap Target) |
| :--- | :--- | :--- |
| **预测控制求解器** | • 窗口常 jerk 稀疏二次规划，默认 PIQP（`QpBackend::kPiqp`）<br>• Clarabel 与 OSQP 同库可选 | • 基于自适应步长的实时 SQP 求解器 |
| **点目标镇定** | • SGR 相空间可停车集合解析投影算子<br>• 终局时间最优收尾停稳协议（MIR 状态接续） | • 笛卡尔空间直接目标输入封装（`setCartesianGoal`） |
| **几何安全屏障** | • 构型空间离散时间一阶 CBF 不等式<br>• 基于极限减速度投影的动态制动预留裕度（Brake Margin）<br>• 序列凸规划（SCP）多步重锚点迭代机制 | • 三阶高阶屏障函数（HOCBF）代数约束<br>• 显式终端可停车集合硬约束消除软松弛 |
| **动态参考滤波** | • Track / PSF 模式与 `MirRealtimeSource` 实时信号跟踪源<br>• 无状态预测安全滤波（CBF 行 + 限幅盒） | • 弧长几何路径参数化与动态进度调度（RMPCC / `Yielding`）<br>• 跨同伦分支的在线路径自适应更新 |
| **全局路径规划** | • 离线 `WorkspacePlanner`（工作空间直线阻断评估）<br>• 离线 `RrtPlanner`（基于 MORA 场景克隆的 RRT-Connect）<br>• 路点顺行步进控制器（`walkViaChain`） | • 异步常驻在线规划守护线程<br>• 基于停滞信号（`stalled`）的动态自主同伦重规划触发 |
| **硬件协议与传输** | • Agilebot C12A 原生二进制无依赖编解码器（TCP:5604）<br>• UDP:5605 实时伺服状态观测旁路与自适应时延估计<br>• 16 ms 宏步至 1 ms 微步的解析三次多项式保真插值 | • 双控制柜硬件时钟硬同步规程 |
| **环境与感知接入**| • 最多 4 个预注册、固定形状动态障碍物位姿单槽覆盖写缓存 | • 3D 点云在线滤波、快速凸分解与不可变快照原子替换 |

---

## 3. 系统核心模块演进现状

| 模块名称 | 源码路径 | 算法状态与关键数据结构 |
| :--- | :--- | :--- |
| `StateEstimator` | `estimation/` | 跟踪已发解析指令 $(q, v, a)$，为每轮 QP 提供无相移初值；闭环时延交叉相关估计。 |
| `regulateSetpoint`| `reference/` | 基于加加速度极限计算相空间可停车区间 $[\underline{d}, \overline{d}]$，完成目标人工平衡点投影。 |
| `MPCSolver` | `mpc/` | 组装稀疏矩阵，决策变量为分段常加加速度 $w_k$；内嵌变量非量纲化与行平衡缩放。 |
| `SafetyLimiter` | `safety/` | 物理位置、速度、加速度与加加速度四阶限幅盒在单步离散时间上的解析交集投影。 |
| `CollisionQuery` | `collision/` | 层次包围盒碰撞检测，提取最近接触特征对 $(h, \nabla_q h)$；见证点时间迟滞滤波。 |
| `MicroiMPC` | `runtime/` | 统一顶层调度器，无状态预测安全滤波：`ReferencePolicy` 选择参考来源，安全由 CBF 行与限幅盒承担。 |
| `RealtimeLoop` | `runtime/` | 16 ms 宏周期驱动、三次多项式展开、逐毫秒限幅校验与 TCP ACK 流水线管理。 |


MORA 与 MIR 是硬依赖：MIR 只生成参考轨迹（终点停稳、离线时间参数化、对照基准），不进每窗 QP，见 [product.md](product.md) §7。运行期是否用 CBF 由 `CbfConfig::enabled` 决定。

## 4. 实机要点

- 默认 TCP :5604；UDP :5605 可选；`use_rpc` 才拨 NNG :5600。

- batch 要 seq 0 握手。`startup_hold_segments` 先灌静止包。

- 上实机必须带 `--start` / `START`（没有默认 `getJointsFeedBack`）。

- 发前校验：逐个 1 ms frame 检查解析 q/v/a/j 关节盒。

- `segment_wall_budget_s` 只算除 ACK 以外的活；`ack_timeout_s` 不要短于一窗。

- 收尾等待：ACK = 入队不是播完；开反馈按 `FeedbackJointState.time_stamp` 等播完（提前结束），无反馈等 `drain_after_last_s`（默认 60 ms ≈ 上一段 + 本段 + 余量）。不要关反馈又只等一窗就拆 TCP。

- 上机顺序：`--hold` → `--replay-deg`（无 QP）→ 空旷 `--delta-deg` → 再 `--cbf`。四步验收的完整说明在 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) §6。

- `TRACE` 已有每包 slack / h / 限幅比 / 求解耗时、真最小间隙与对标识（`min_clearance_m` / `closest_pair`）、对向（`opposing_rows`）、停滞（`stalled`）与未收敛计数（`unconverged_steps`；`max_consecutive_unconverged > 0` 时连续未收敛升格为安全事件停发）。`result.servo_delay_s` 给出 command→servo 延迟（交叉相关），作为发送环诊断；CBF 已无延迟距离项。光滑值若做了，必须和真距离对照。

## 5. 怎么跑

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

| 入口 | 内容 |
| --- | --- |
| `microi_mpc_direct_p2p_cbf` | 直连 P2P + CBF |
| `microi_mpc_nullspace_escape_experiment` / `_finite_obstacle` | 零空间机制 A/B：park→load 正面阻挡和有限箱场景，见 [experiments.md](experiments.md)“当前零空间实验”；按 1 mm slack 门限停止 |
| `microi_mpc_rrt_regulate` / `python example/python/realtime.py` | `USE_RRT` 对 PSF 和 Regulate 是同一条离线路点链。Regulate 逐点 `set_goal`；PSF 逐点 `update_target`。`USE_RRT=False` 时两条都是起点直达终点 |
| `python example/python/realtime.py --strategy psf` | PSF：每窗由内部 MIR 从当前 command 状态生成名义窗口（`--mode direct|optimize-fast|optimize|predictive`，默认 optimize）→ MPC-CBF 滤波；离线预览 + 可选 scene_viz。`--plot` 画每步命令态的最小距离和各轴 q/v/a/jerk |
| `python example/python/rrt_track_pipeline.py` | RRT 链 → MIR 逐点参考 + settle 切换（位置/速度带、连续包数、超时中止均可配）→ Track 执行；事件触发时重定时当前点，RRT 不再重算 |
| `microi_mpc_regulate_realtime --dry-run` / `--ip` | C++ 发送环 |
| `python example/python/teach_pendant.py` | MORA 示教器记关节 |
| `python example/python/dual_arm.py` | 双臂 P2P 三模式对比：`direct` 12 维直连（中途穿深 −32 mm）/ `6d` 两实例 Track + 事件重规划（到达，+28.7 mm）/ `12d` 统一 12 轴单 QP（到达，+45.4 mm）；`--bench` 计时（12D mean≈6D 两 QP 之和），`--no-cbf`、`--plot`（回放默认开，`--no-viz` 关闭） |
| `python example/python/dual_arm_logistics.py` | 双臂物流往返：两实例 Track，同时出发，到达即接下一段 |
| `python example/python/ball_track_demo.py` | 双臂各追一个小球：两实例 Track + `MirRealtimeSource`；`--mode ruckig|fast|optimize|predictive`（默认 optimize）、`--compare`、默认回放两臂轨迹与两球（`--no-viz` 关闭）、`--plot` 保存曲线 |

## 6. 路线

当前实现包括实时层闭环（参考策略 + CBF + 发送环；Regulate 下即 SCM）和预注册固定形状障碍的位姿更新。完整产品仍缺三项能力：**动态拓扑或点云环境、笛卡尔目标入口、在线选择绕行方向**。前两项依赖 MORA 接口，明细见 [mora_todo.md](mora_todo.md)，建议顺序如下：

```text
① 点云 → 多凸块（MORA，C++）     先用离线 PLY 验证「凸分解 → 距离查询」流程
② ReplaceSource + 读者快照（MORA）静态 CAD 仍在，相机层可热替换
③ 少分配的 DetectCollision（MORA）给 16 ms 窗留出算术时间
④ 本库 CollisionQuery 改读快照     CBF 公式不动
⑤ 本库 setCartesianGoal           调现有 C12A IK，只包一层，不重写 IK
⑥ 规划层 / 绕行方向切换       离线 RRT 已实现（0.2.0）；剩线程、数据交接缓存、停滞触发（threads.md）
⑦ 延迟标定 + 真机闭环验收          按 protocol 的四步验收
```

⑤ 不依赖 ①–④；⑥ 的离线部分（0.2.0，见 §8）不依赖动态快照，上线版还需要 ④ 的动态快照与停滞诊断；⑦ 贯穿始终。感知线程与实时层的角色边界在 [threads.md](threads.md)。

顺滑（快速抖动）的根因与分期路线见 [survey.md](survey.md) §5：短期修求解器截断与窗间 jerk 连续性，中期参考轨迹 + QP 安全滤波分层，长期 HOCBF / 终端约束。不改变 ①–⑦ 的排期，短期项可穿插进行。

被明确排除的东西：把预测时域拉到秒级、在实时层注入切向偏置（零空间逃逸率的完整注入点分析见 [sgr_nullspace_escape.md](sgr_nullspace_escape.md)）、把 OcTree / ESDF 当实时层几何、在本库实现凸分解或第二份场景图。理由分别见 [regulate.md](regulate.md) §8、[survey.md](survey.md) §4。

实时层与规划层的职责边界见[设计前提](README.md#设计前提)。

## 7. 已完成记录：0.1.0 动态障碍位姿缓存

本节记录 0.1.0 已完成的设计和验收结果，不是待执行计划。当前路线以第 6 节为准。

### 7.1 交付范围

0.1.0 没有接点云或环境快照，只处理**启动时已经注册、形状和数量固定、运行中只改变世界位姿**的动态障碍。调用方慢线程默认每 200 ms 产生一帧障碍位姿，MicroiMPC 的 16 ms 实时线程在窗首应用最新帧，再用 SCM 重解 QP。

0.1.0 已交付以下能力：

- `dynamic_obstacles.h` 定义数据约定、单生产者/单消费者、只保留最新一帧的缓存、全量校验和诊断。

- `SceneLoaderOptions::dynamic_device_ids` 将动态设备注册为 `ObjectGroup`。

- `CollisionQuery::applyDynamicFrame` 应用位姿帧；`MicroiMPC::submitDynamicObstacleFrame` 提交普通数据。实时线程在窗首读取最新帧并重置接触迟滞。

- Python 绑定、单元测试和真实场景闭环测试已经覆盖“障碍靠近后余量变小、移远后恢复”。

- `tools/probe_dynamic_frames` 生成测试帧；`dynamic_obstacle_cbf.py` 运行真实 SCM 并记录命令。

- `scene_viz --dynamic` 将命令和障碍快照组装成 MORA `PathVisualizationTrack`。查看器只支持左右键逐帧查看，不参与控制决策。

这里的“避障”仍是 SCM：障碍挡住目标方向时减速、停住并上报；障碍移开后继续朝原关节目标运动。不做 RRT、绕行方向切换或自动绕行。

```text
程序生成的障碍轨迹（默认 5 Hz，可配置）
    │
    ▼
调用方慢线程：生成 DynamicObstacleFrame
    │  单生产者单消费者、只保留最新一帧的缓存；不调用 MORA
    ▼
16 ms 实时线程：窗首取最新帧 → SetTransform → reset hysteresis
    │
    ▼
MORA DetectCollision（自动刷新 broadphase）→ CBF → SCM → 16×1 ms
```

### 7.2 为什么先做位姿缓存

MORA 的 `ObjectsBase::SetTransform()` 已经更新 FCL transform 和 AABB；下一次 `DetectCollision()` 会先执行 `CollisionChecker::Update()`，因此移动已有障碍不需要改 MORA。真正的并发约束是 MORA 环境非线程安全：慢线程不能一边 `SetTransform`，实时线程一边查询。

0.1.0 采用**位姿缓存 + 实时线程应用**：

- 慢线程只写普通数据，不持有或修改 `PlanEnvironment`。
- 实时线程独占 MORA 环境，只在一个 16 ms 窗开始时应用完整帧，然后查询。
- 不需要 clone、双环境或原子环境快照；新增成本只发生在有新版本的窗。
- 接口按“版本化环境更新”设计，不把 MORA `SetTransform` 暴露给调用方。未来点云后端可把同一消费语义换成不可变快照，而不改变 SCM。

这条路线只适合固定形状/数量的障碍。点云分解会改变凸块数量和拓扑，仍留给后续版本的快照后端。

### 7.3 数据约定

```cpp
struct DynamicObstaclePose {
 ObstacleId id;
 mora::SE3 tf_world_obstacle;
};

struct DynamicObstacleFrame {
 std::uint64_t sequence;
 SteadyTime source_time;
 std::array<DynamicObstaclePose, kMaxDynamicObstacles> poses;
 std::size_t size;
};
```

- 障碍在启动冷路径注册，ID 稳定且映射到 MORA 已有对象；运行中不增删、不改形状。
- 每帧必须包含全部已注册动态障碍且每个 ID 恰好一次。未知、重复、缺失 ID，非有限位姿，倒退的 sequence/time 都拒绝。
- 第一版 `kMaxDynamicObstacles >= 4`，禁止实时层动态分配。
- 缓存是单生产者/单消费者有界队列；实时线程一次取走，应用 sequence 最大的一帧。生产过快时丢旧帧并计数，不积压历史环境。
- `source_time` 使用单调时钟；诊断分别记录 frame age、sequence、应用时间、丢帧数和拒绝原因。

建议的公开边界是 `submitDynamicObstacleFrame(frame)`；它只复制和校验普通数据，不直接改环境。内部环境应用接口保持私有，为未来 snapshot handle 留出替换点。

### 7.4 调度与安全语义

| 项 | 0.1.0 约定 |
| --- | --- |
| 慢速参考层周期 | 默认 200 ms，可配置；测试 50/100/200/500 ms |
| 过期阈值 | 默认 600 ms，即连续约 3 个默认更新周期没有新帧 |
| 过期动作 | 不再朝目标前进，进入停车/保持并上报；新鲜帧恢复后可继续原目标 |
| 障碍速度 | 每个障碍配置 `max_speed_m_s`，超出相邻帧位移上限则拒绝该帧并停 |
| 帧间余量 | 动态 pair 使用 $d_{dynamic}=v_{obs,max}(t_{age}+T_{window}+t_{brake})$ 追加到安全距离 |
| 同窗一致性 | 每窗最多应用一帧；该窗全部 CBF 行使用同一 sequence |
| hysteresis | 应用新帧后清空 witness hysteresis，避免旧的接触点对绑定到新障碍位姿 |
| 无更新窗 | 不调用 `SetTransform`，直接复用当前环境 |

帧间余量只加到包含动态障碍的 pair，不能抬高所有静态 CAD 行。若余量已使目标方向不可行，正确结果是停，不是用松弛量换取更大的 slack。`max_slack > 1 mm` 仍拒绝在线发送。

### 7.5 实现过程

#### M0：验证 MORA 基础能力

- 在独立测试中注册一个 box，循环 `SetTransform` 后调用 `DetectCollision`，验证距离、最近点和法向随位姿变化。
- 验证 1 个与 4 个障碍的 `SetTransform + DetectCollision` p50/p95/p99；目标是加上现有 QP/fill/gate 后仍小于 16 ms。
- 验证对象 ID 到 MORA 对象的稳定映射，以及 unknown/missing object 的失败行为。

#### M1：固定障碍注册与位姿缓存

- 冷路径注册 `DynamicObstacleSpec{id, mora_object_name, max_speed_m_s}`；只引用 MORA 环境已有对象，不维护第二份几何。
- 实现固定容量、单生产者单消费者缓存、sequence/time 校验、只保留最新一帧的取走语义和 dropped/rejected 计数。
- 先用程序生成的单移动箱体：远离 → 靠近 → 完全阻挡 → 静止 → 移开。

#### M2：SCM 窗首应用

- 在 `computeStep()` 的碰撞查询前调用一次 `applyLatestDynamicFrame()`。
- 只由实时线程执行 MORA `SetTransform`；应用完整帧成功后才更新 active sequence。
- 一帧部分失败时不保留半更新环境：应用前保存旧 pose，失败则全部回滚并进入保持。
- 对动态 pair 加帧间运动余量；增加 过期/速度上限/版本诊断。

#### M3：状态机与恢复

- 状态为 `Fresh`、`StaleStopping`、`StaleHeld`、`FrameRejected`。
- `Fresh → StaleStopping` 后只允许 jerk/acc/vel 连续地刹停；不能直接重复当前位置造成命令导数跳变。
- 新鲜合法帧到达后重新评估 CBF；安全且 slack 未超标时恢复原目标，否则继续保持。
- 障碍完全挡路与过期必须区分诊断，方便未来点云链定位是“真的挡住”还是“环境没更新”。

#### M4：MORA `traj show` 动态障碍（indexed track 已实现）

- MORA `PathVisualizationConfig::SetTracks` 接收每个路径点的机器人关节与完整动态对象快照；该接口只依赖 MORA 自己的 `PathVisualizationTrack` 类型，不依赖 MicroiMPC。

- `PathVisualizationBuilder::LoadEnvironment()` 在创建 OSG 环境节点时保存 `object_name → osg::MatrixTransform` 映射。固定障碍集合在 viewer 启动时建图，运行中不重建 mesh。

- `PathTrackingHandler::Seek` 先应用 indexed object snapshot，再提交机器人索引；任一对象更新失败时整次切换拒绝。

- MORA 只支持 Left/Right 点动当前 track、Up/Down 切换 track；不提供 Live buffer、后台 producer、过期 HUD、播放时钟或自动播放。

- `traj show` 不读取 SCM 实时线程正在修改的 `PlanEnvironment`。MIM 先完成控制并记录同源命令/障碍帧，再构造完整 indexed track；可视化不反向参与安全决策。

- 保持旧 `ShowPath` / `ShowPaths` 调用兼容：没有动态帧来源时行为、键盘控制和碰撞调试与现在相同。

- 每个 sample 必须包含相同完整对象集合；未知/重复对象名或非法 SE3 在 viewer 启动前拒绝，不在运行中增删 OSG 节点。

#### M5：1/4 障碍集成与压力测试

- 单障碍做功能验收；4 障碍做 CBF 行切换、soft-min、opposing 和实时预算压力验收。
- 慢速参考层周期扫 50/100/200/500 ms，障碍速度扫到声明上限；记录最小真实间隙、slack、未收敛、过期次数与 work p50/p95/p99。
- 失败注入：丢帧、重复 sequence、时间倒退、NaN pose、未知/缺失 ID、超速和生产线程退出。

### 7.6 MORA `traj show` 现状与改造方案

MORA 的碰撞环境和 `traj show` 可视化能力要分开看：

- **碰撞支持动态位姿**：已有 `SetTransform` 和查询前 broadphase `Update()`。

- **indexed track 已支持**：MORA viewer 保存直接命名对象对应的 transform node，`Seek(index)` 原子应用同索引的机器人关节与障碍快照；MIM 不再自建或直接移动可视节点。

- **`ObjectGroup` 仍有缺口**：当前 MORA `LoadObjectsTracked` 展开组内几何时不登记组节点，不能用组名驱动整组可视变换。MIM 合成 box/sphere 在 viewer 中注册为同名直接对象；复杂动态设备组要等 MORA 提供组级 tracked node。

- **无在线显示**：MORA 已删除 Live frame/buffer/update callback；OSG 只显示 viewer 启动前构造好的 indexed samples，不与 MIM 控制线程并行。

- **Viser 只作辅助对照**：它已有 `RenderedObject.update_pose()`，可复用相同帧做 Web 展示，但不能替代 0.1.0 对 OSG `traj show` 的交付。

### 7.7 验收标准

| 场景 | 通过条件 |
| --- | --- |
| 静止动态障碍 | 与同位姿静态障碍的 $h$、最近点、法向和 SCM 命令在容差内一致 |
| 单障碍靠近 | sequence 单调，动态余量随 frame age 增长，SCM 连续减速且不穿障 |
| 完全阻挡 | 停车并保持，上报 blocked；不生成切向偏置或隐式 via |
| 障碍移开 | 保留原目标，合法新帧到达后自动恢复 |
| 600 ms 过期 | 连续刹停到保持，上报过期；不拿过期位姿继续前进 |
| 坏帧/超速帧 | 整帧拒绝、环境不半更新、进入安全状态并报告原因 |
| 4 障碍压力 | 无数据竞争、无堆增长；`computeStep + fill + gate` p99 小于 16 ms |
| MORA `traj show` | 机器人轨迹和 1/4 个动态障碍同屏；HUD sequence/age 与控制日志一致，旧静态调用不回归 |
| 控制/显示一致性 | 控制与 viewer 使用相同源 frame sequence；两边可跳帧，但不拼接半帧，也不共享可变环境 |

### 7.8 版本边界

- 点云 IO、滤波、分割、凸分解、动态凸块增删或变形。
- MORA 不可变环境快照、`ReplaceSource` 或双环境交换。
- `traj show` 运行中新增/删除对象或替换 mesh；0.1.0 只更新启动时已有对象的位姿。
- RRT、路图、homotopy、自动切换绕行方向和笛卡尔目标入口。

后续点云版本复用 `DynamicObstacleFrame` 的 序号 / 时间 / 过期 / 诊断语义，但把“固定对象位姿数组”替换为 MORA 发布的不可变环境的快照句柄。届时慢线程构建完整环境，实时线程只原子切换句柄，不再逐对象 `SetTransform`。

## 8. 已完成记录：0.2.0 离线 RRT 路点链

本节记录 0.2.0 已完成的慢速参考层验证。在线规划线程仍属于后续工作。

### 8.1 交付范围

目标形态是 RRT 慢速参考层 + QP 实时层：规划线程在自己的 Scene clone 上做 RRT 或路图搜索，再通过缓存发送下一个路点；实时层只调用 `setGoal` 跟踪。0.2.0 已在线程外验证完整链路，但没有加入规划线程和路点缓存：

```text
RrtPlanner（离线，MORA RRT-Connect，场景 clone）
    │ 路点链 q_0 … q_N（绕行路线类别决策在这里）
    ▼
walkViaChain：挨个 setGoal(via_i) → computeStep 到停稳 → 下一个 via
    │
    ▼
SCM 实时层（每 via 仍是纯 SGR + CBF，看不到整条链）
```

0.2.0 已交付以下能力：

- `RrtPlanner` 封装 MORA RRT-Connect。规划环境来自 `PlanEnvironment::Clone()`，不与实时层共享可变状态。

- `walkViaChain` 对每个路点调用 `setGoal` 和 `computeStep`，停稳后再进入下一路点。slack 超过 `kBarrierHoldM` 或步数超限时中止，并报告路点编号。

- `example/rrt_regulate.cpp` 提供 park→load 演示和 CSV 导出。

- `example/python/realtime.py` 的 `USE_RRT` 对 PSF 和 Regulate 是同一条路点链。Regulate 逐点 `set_goal` 并走预览、可视化和可选实机；PSF 逐点 `update_target`。`USE_RRT=False` 时两条都是起点直达终点。

- C++ 测试覆盖深穿路径、直接连通路径、穿障起点拒绝和真实场景全链走行；Python 绑定由 `tests/python/test_rrt_planner.py` 覆盖。

### 8.2 三个必须同步的配置

离线调通时发现以下三个配置必须保持一致：

#### 规划余量与实时层气隙一致

`RrtPlannerConfig::safe_distance_m` 是 RRT 校验器使用的余量；默认 0 只拒绝穿透。若路点到障碍的距离小于实时层 CBF 气隙，实时层会停在安全约束前，无法判定该路点已经到达。

C12A 装载点的物理净空约为 5.6 mm，因此 15 mm 气隙不可达。演示和测试将规划与执行两端都设为 5 mm。

#### 离线走行使用实机窗口

`walkViaChain` 的每一步都是一个 SGR 窗口，前瞻长度为 `control_period × horizon`。若直接使用通用离线工具的 4 ms 默认值，前瞻只有 64 ms，每窗口在保证能停住的前提下只能推进约 0.49 mrad，整臂实测速度约 1 mrad/s。

代表实机行为时，必须显式设置 16 ms × 16 = 256 ms：`control_period = kAgilebotSegmentPeriodSeconds`、`mpc.horizon = 16`、`mpc.polish = false`。

#### 规划与执行加载同一场景

规划与实时层必须使用相同的 `SceneLoaderOptions`，尤其是 `load_flange_tools`。若 RRT 按裸臂规划，而实时层加载了工具，CBF 可能在目标前约 0.5 rad 处停止，导致路点无法完成。

完整的 RRT 参数说明见 [tuning.md](tuning.md) 第 1 节，包括离散校验分辨率、连接角、局部采样和惰性校验。

其中 `discrete_check_time_s` 只作用于 `kRuckigJoint` 插值和轨迹后校验；默认的 `kLinearJoint` 只使用角度分辨率。

### 8.3 验证数字

| 项 | 结果 |
| --- | --- |
| park→load RRT | 30 ms 量级、3 路点（含首尾）、路径 2.93 rad、min clearance 5.6 mm |
| 直线对照 | 该直线路径穿入机器框架约 37 mm；没有 CBF 时，SGR 无法安全通过（`direct_p2p_cbf` 的既有结论） |
| SCM 全链走行 | 631 步 ≈ 10.1 s，终点误差 8.9 mrad（< 10 mrad settle），min 真实间隙 11.7 mm ≥ 0，slack ≤ 0.95 mm |
| 单测 | 7 个 RRT/走行用例全过（含场景缺失跳过）；全程无穿透断言 |

### 8.4 版本边界

- 规划线程、路点缓存和停滞触发；接口约束已经写入 `threads.md` 第 3、4 节，计划在后续版本接入。
- 实机上 RRT（`RealtimeLoop` 不动；0.2.0 的走行是离线 `computeStep`）。
- RRT 在线重规划 / 经验库（`RetrieveRepairRRT`）、动态障碍参与规划（规划层仍看静态场景 clone）。
- 绕行路线类别锁定与绕行方向翻转抑制（`regulate.md` §8；离线链天然锁定绕行方向，上线才需要）。

## 9. 0.3.0 轨迹能力与安全执行（已实现）

本节是 0.3.0 的**实施计划与状态记录**；现行 PSF 设计见 [psf.md](psf.md)，当时的 Track/Fallback 状态机归档在 `archive/notes/track_fallback_state_machine_0_3_0.md`。它实现了 [survey.md](survey.md) §5 的中期方向（参考轨迹生成运动、QP 作为安全滤波器）：保留 `Regulate`（静止目标），新增 `Track`（移动参考轨迹跟踪），并将可回退能力定义为独立的 `StoppableBackup` 安全约定。`RealtimeLoop` 仍是唯一的 1 ms command 位置流出口，1 ms 填充、校验和 ACK 记账不变。本计划与 §6 的 ①–⑦ 并行推进。

**实施状态**：前置（`ReferenceValidator` / `StoppableBackup`）、A（`PositionMpc::ReferenceMode::kTrack`）、B（`NominalSource` / `MirNominalSource`）以及 C 的 sequence / source time / age、只保留最新一帧的参考窗口缓存、从 command 状态重接续已实现，C++ 测试覆盖前置契约、制动验证、Track 跟踪与运行时模式机，Python 绑定覆盖端到端。**参考走完是正常结束**：在窗口末端停到终点并继续跟踪该端点直到 command 收敛；`stale_after_s = 0` 关闭过期停机（预计算窗口在被走完前一直有效），`backup_message` 报告回退拒绝原因。`TrackConfig` 默认关闭，`Regulate`（SGR）行为不变；本节的“后续阶段”（几何路径、进度管理、在线路径更新）未做，逐轴可停车投影仍不等于碰撞环境下的递归安全证明。

路径点、轨迹采样点和静止目标是三种不同语义：几何路径点是描述，轨迹采样点是时间描述，静止目标是控制语义。原始路径点不直接等价于独立 `setGoal()`。

### 9.1 交付范围

```text
上层目标 / 参考轨迹运动 / 路径进度
        │
        ▼
ReferenceValidator → Governor / MIR → NominalSource
        │  q/v/a/j 参考窗口 + sequence / source time / age
        ▼
MPC-CBF 窗口 QP：Track 代价；CBF 行仍只约束预测 command
        │  候选前缀 + 已验证制动尾段（StoppableBackup）
        ▼
提交：只有实际发送的前缀推进 command 状态、回退缓存和参考进度
        │
        ▼
RealtimeLoop 1 ms command 位置流（不变）
```

- **三种状态**分开维护：`NominalState`（参考，只读）、`FilteredState`（候选，待发）、`CommandState`（已发，下一窗唯一真实起点）；MPC 与参考轨迹生成都从 `CommandState` 接续，不用 nominal 或 servo 当起点。
- **状态机**：参考策略 `ReferencePolicy::{Regulate, Track}` 与安全执行状态 `ExecutionState::{Following, Deviating, FallbackBraking, Held}` 正交维护；`Fallback` 属于执行状态，不是第三种参考。异常制动从最后实际发送的 command 边界接续已验证刹停，policy 保持 Track，制动力走完后进 Held 等待重接续。`Yielding`（降低参考进度）尚未实现。`ControlMode` 仅作兼容压缩视图。（0.3.0 状态机已删除，原文见 `archive/notes/track_fallback_state_machine_0_3_0.md`。）
- **输入准入** `ReferenceValidator`：NaN/Inf、维度错误、时间倒退、非法版本、越界静止目标拒绝并保留上一合法参考；声称可直接执行但导数不一致或超限的轨迹不静默重定时。
- **参考轨迹源** `NominalSource`：包装 MIR（`mirPlanStates` / `RealtimeSignalTracker`）；MIM 实时路径不依赖 MIR 内部状态机，MIR 不读障碍、不决定 CBF 是否满足、不直接改 `CommandState`。
- **诊断**：参考策略 / 执行状态、偏离量、`max_slack`、真实净空、fallback 次数、回退有效性 / 拒绝原因（`backup_message`）、参考 sequence/age 进 TRACE。

### 9.2 安全语义：目标与回退分离

| 参考策略 / 执行状态 | 正常性能目标 | 必须维护的安全条件 |
| --- | --- | --- |
| `Regulate`（策略） | 朝能停住的静止设定点运动 | 候选命令及回退满足约束 |
| `Track`（策略） | 跟踪移动参考轨迹状态，不在每窗主动停车 | 接受动作后仍保留有效回退 |
| `FallbackBraking` / `Held`（执行状态） | 执行已验证的制动方案 | 制动全过程满足约束，持续监控环境有效性 |

- Track 允许 $v_N\ne0$，但要求预测末端落在回退可行域 $\mathcal X_B(t_N)$ 内，且连接段与制动尾段都要验证；验证对象是**实际准备发送的运动**（含求解结果越界限制、limiter、1 ms 填充），验证原始 QP 解后再改命令会破坏验证依据。
- CBF 只约束预测 command 状态，nominal 只进代价；`max_slack > 1 mm` 仍是停止线，不因追参考放宽或用松弛量换取安全约束。
- 动态环境里静止不等于永久安全。回退验证必须声明障碍运动假设、快照 age、通信排队和不可撤销已发前缀的覆盖；旧方案失效且新方案未通过时报告**失去回退依据**，走既有二类停止，不把该动作称为已证明无碰撞的 backup。
- 逐轴可停车区间、软终端惩罚和 brake-aware CBF 都不等于碰撞环境下的递归可行证明；0.3.0 的回退集只是工程内近似，域外状态明确拒绝。

### 9.3 每窗提交协议

1. 初次进入 Track 前，从 command 边界建立并验证初始回退方案。
2. 每窗生成 nominal，QP 给出候选 command 时域。
3. 验证候选连接段及其末端制动尾段；成功才提交第一执行窗，并缓存剩余安全续接。
4. 新候选失败时，在旧方案仍然有效的前提下执行其剩余部分，不临场寻找停车动作。
5. 只有实际提交的命令推进 command 状态、缓存索引与参考进度；缓存绑定场景版本、状态边界和时间有效范围。

### 9.4 开工前置：设计变更同步

引入移动参考和每窗 nominal 重算涉及现有架构边界，编码前先完成文档变更：

- `AGENTS.md` 硬规则与 `product.md` §7：把「MIR 不进每窗 QP / 不做每窗重规划」改为新边界——参考轨迹可每窗重算，安全仍归 CBF，MIR 不读障碍、不参与避障。
- `survey.md` §5、`regulate.md`：写清 SGR 与 Track / Fallback 的关系（SGR 是静止参考 + 静止终端的特例，继续服务静止目标和 Fallback）。
- `docs/README.md` 阅读地图补上本节与设计文档的链接。

### 9.5 分阶段实施

#### 前置：输入准入与能停住的回退基础

- `ReferenceValidator` 与参考调节策略（输入语义、接续策略、进度预算）；不再叠一套与 MIR 重复的逐轴裁剪器。
- `StoppableBackup` 独立安全约定：制动候选生成与验证、续接状态、有效性报告；`Regulate` 继续作为静止目标调节器，二者不直接等同。
- 验收：已验证回退域覆盖非零 v/a、临近关节限位与多接触制动，域外明确拒绝，不承诺任意盒内状态可安全停车；坏输入不产生未经验证的发送；新 QP 失败能接续有效缓存，缓存失效时报告并进入既有停止流程；候选连接段、制动尾段与最终填充全部验证，记录最小真实净空、解析状态限幅比与计算时间。

#### A：移动状态参考

- `PositionMpc` 的静止参考 $q^\star$ 扩为逐窗状态序列 $\{(q_{r,k},v_{r,k},a_{r,k},j_{r,k})\}$；jerk 项写成相对 nominal 的偏差，终端跟踪 nominal 而不是默认 $(v_N,a_N)\to0$。
- 四组限幅范围、CBF 行、松弛、限幅、填充、校验全部复用，CBF 公式不动。
- 验收：Track 不每窗主动停车；空旷环境 command 接近 nominal；CBF 激活后偏离受控；接受的 Track 窗口保留有效安全续接，`Fallback` 能从其 command 边界连续执行；`Regulate` 行为不变。

#### B：MIR nominal adapter

- `NominalSource` 接口 + MIR 包装；从已发 command 状态接续；按控制窗取原生 $v/a/j$；在线更新目标不引入 q/v/a 跳变；提供刹停原语作为 backup 生成基础。
- MIR 不修改 `CommandState`，不直接向 `RealtimeLoop` 发送轨迹。
- 验收：参考轨迹生成失败、过期或无法接续时当窗进 `Fallback`，无未过滤命令下发；生成耗时满足 16 ms 窗预算，或走慢线程只保留最新一帧的缓存并带参考年龄 / 过期语义。

#### C：参考版本与连续切换

- trajectory sequence、source time 与 age、只保留最新一帧的参考窗口缓存、从 command 状态重新接续、过期/切换失败进 `Fallback`（`stale_after_s = 0` 关闭过期停机）；参考走完在末端停到终点并继续跟踪到收敛，不回退。
- 接受窗口后才推进 nominal 时间（允许重定时的参考）；绑定外部时钟的参考不能固定不变，失跟按有效性与回退约定处理。
- 诊断：nominal deviation、progress、rejoin、fallback 计数、`backup_message`。
- 验收：切换与恢复过程无命令跳变；参考过期不产生未经验证的发送；偏离只作诊断上报，不触发回退；参考耗尽后 command 收敛到其末端位置。

### 9.6 验收标准

| 场景 | 通过条件 |
| --- | --- |
| 空旷直达 | 到达时间接近 MIR 基线（差 < 5%）；最小净空不受影响；无新抖动 |
| 近障碍边界通过 | 安全约束激活后命令有界偏离参考轨迹，无穿透，偏离有界 |
| 完全阻挡 | `Fallback` 刹停并保持，上报 `blocked` / `stalled`；不生成隐式路点 |
| 动态障碍移开 | 新参考轨迹通过回退验证后恢复；恢复过程无命令跳变 |
| 参考轨迹失效注入 | 参考轨迹失败 / 过期 当窗进 `Fallback`，无未过滤命令下发 |
| 参考走完 | 在末端停到终点并继续跟踪到收敛（`Track`，不回退），不提前停车 |
| 数值回归 | solve p99 与 SGR 模式同量级；fallback 次数、偏离量、模式进 TRACE |
| 实机回归 | 仅启用 SGR 的配置按原有四步流程验收；Track 由独立配置开关启用 |

实测（[experiments.md](experiments.md) §8.18）：近障碍边界通过、完全阻挡、动态障碍移开三个场景已完成闭环验证；**空旷场景到达时间为 MIR 基线的 1.45 倍，尚未达到差值 < 5% 的目标**，回归测试采用 1.6 倍的时间上限。

### 9.7 版本边界

- 几何路径 $q_{path}(s)$、路径投影与进度估计、速度 / 进度调节、在线路径更新与慢速参考层规划衔接（后续阶段）。
- 规划线程 / 路点缓存 / 停滞触发仍按 §8.4 留待后续；Track 不附赠在线重规划。
- 形式化的回退集不变性证明与 PSF 同级递归安全声明；0.3.0 只做有界时间推演的工程验证。
- 动态拓扑 / 点云快照、MORA `ReplaceSource`（0.1.0 边界延续）；笛卡尔目标入口（§6 的 ⑤）照旧独立推进。
- 不做：把 nominal 写进安全论证、在 CBF 行里隐式调速或调路径进度、把原始路径点当独立 `setGoal()`、在实时层做绕行路线类别选择。

## 10. 已完成记录：0.4.0 实时参考与实验求解路径

本节记录 0.4.0 已完成的工作。`Track` / `Fallback` 安全约定仍以第 9 节为准。

0.4.0 已交付：

- **`MirRealtimeSource`**：慢线程把运动目标观测 $(q,v,a)$ 交给 MIR `RealtimeSignalTracker`，采样窗口经缓存进入 Track。`ball_track_demo.py` 用它让双臂各追一个球。
- **Track 代价默认** 与 `realtime.py --strategy psf` 对齐（速度 / 加速度 / jerk = 5 / 1 / 0.1）。
- **PIQP 为产品默认 QP 后端**（Clarabel / OSQP 同库可选）和 **SCP CBF 重线性化**（`scp_iterations=1` 即现状）。
- **双臂演示**：`dual_arm_logistics.py`；`scene_viz --track` 可与 `--dynamic` 同步回放。

未做：几何路径进度、在线路径更新、规划线程、IK 入口、动态拓扑 / 点云快照。Clarabel 与 SCP 不是产品默认。
