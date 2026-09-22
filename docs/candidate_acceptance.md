# QP 候选解验收（开发中）

## 已实现的契约

- OSQP SOLVED、SOLVED_INACCURATE、MAX_ITER_REACHED 返回候选向量；其他终止
  状态拒绝。返回向量并不等于允许提交。
- 只要硬 q/v/a/j 约束本身有可行解，soft CBF 行不会让数学 QP 变成不可行：
  每个 live safety/decay 行都有同一个非负、无上界的 slack，增大 slack 即可
  满足有限的 CBF 下界。这里的“可行”不代表 slack 小，也不代表几何安全。
  如果硬运动学行本身不可行，CBF slack 当然不能修复它。
- `MPCSolver` 分别计算原始向量与 jerk 裁剪后向量的最坏行，按
  `max(l-Ax, Ax-u, 0)` 恢复为 rad、rad/s、rad/s²、rad/s³ 或 m。
  最坏行按违约量/允许量选择，不跨不同 SI 量直接比较绝对值。
- 验收输出向量。q/v/a 内缩行允许消耗已装配的裕度，随后独立检查所有预测
  恒 jerk 段的物理限值。裕度不是物理盒之外的允许量。
- CBF/slack 行使用 10 μm 的物理行精度（延续原 hard CBF 精度）。soft 行检查
  **包含返回 slack** 的不等式；jerk 盒裁剪后，soft slack 会被增大到执行
  jerk 对应的最小非负修复值。它不改变执行 q/v/a，也不要求 slack 为零，
  不表示几何无碰撞。
  hard CBF 在验收前将 slack 置零。大 slack 的应用停止/重新设目标政策仍需
  明确，当前没有新增隐式阈值或自动恢复机制。
- 物理 q/v/a/j 比较使用 `1e-9 + 1e-9 * max(abs(lo), abs(hi))`，各量以自身
  SI 单位计算，独立于 solver eps。离线提交与发送采样共用检查器。
- 恒 jerk 段检查起终点、a(t)=0 的速度极值点、v(t)=0 的位置极值点。
  不修改 q/v/a，不代表连续碰撞或持续可行性证明。

## 诊断接口

`MicroiMPC::captureFirstRejectedQp(true)` 在 configure 后调用；也可直接用于
`mpc::MPCSolver`。`firstRejectedQp()` 返回首个候选验收失败的快照，只读，
生命周期到关闭/重新启用捕获或对象销毁。不得与 compute 并发使用。

快照包括 P/A/q/l/u、原始/输出解、行物理缩放、初始 q/v/a、jerk/slack/
barrier 缩放、MPC 配置、物理限值、求解状态/残差和拒绝原因。
关闭时不复制矩阵；开启后在首次拒绝时分配内存，不适合产品实时运行。
当前不包含 solver 内部 primal/dual warm start 和自适应 rho 历史；可用于
同一数学 QP 的 cold-start 比较，不能声称精确复现原 ADMM 迭代历史。
solver 在返回候选前直接报告不可行等错误时，当前不捕获此类快照。

合成深度违反 barrier 用例已有同一冻结矩阵的 cold replay 回归：原候选的
加速度行违约超过 1 rad/s²；20000 迭代上限、eps=1e-9、polish 的离线重放
可将逐行物理残差降至各自 SI 单位的 1e-5 内。不同量不可统称为 μm。
这只证明该合成 QP 可达到该精度，尚未定位双臂 6d 难窗或 warm start 因果。

当前回归记录：新增/相关定向 17 项通过（包括拒绝后 command state 不提交）；全量 C++ 在增加重放测试前为
187 通过、8 失败；重装后 Python 57 通过、1 失败。失败仍保留原有断言，
没有把出错视为到达成功。后续需逐个冻结 QP，解决残差验收与实时预算问题。

双臂 6d 受控运行（80 packets）补充结果：默认 200 次迭代在第二个预测
knot 报告 axis 3 加速度硬行违约约 1.64e-3 rad/s²；将 eps 调到 1e-6
但仍使用 200 次迭代，改为第 16 个 knot 速度硬行违约约 6.51e-3 rad/s。
临时使用 5000 次迭代和 eps=1e-6 可以完成进程，但最终误差仍约 0.0108 rad，
最大 soft slack 约 70.48 mm，未达到收敛目标。因此“加大迭代”只说明当前
问题需要更多数值工作量，不能直接作为实时路径修复；默认预算拒绝的是
有限迭代返回的硬运动学出盒候选，不是报告 QP 不可行。

soft CBF 的 post-clip slack 修复已经验证：它只增大对应 slack，不改变实际
jerk/q/v/a，解决了原先由 jerk 盒裁剪造成的 CBF 行假拒绝。硬运动学行仍然
不能由 CBF slack 掩盖。

## 已知未完成工作

严格验收会拒绝原先默认成功的 capped CBF 候选。需冻结相同 QP，检查
行缩放、装配、硬运动学可行性、warm/cold start 与后端交叉验证；不能把不同
闭环调参结果当作同一个 QP 的因果结论。当前没有把 capped iterate 宣称为
QP 不可行，也未加入自动加迭代、jerk 修复或 fallback。

现有加速度 `10*max(eps_abs, eps_rel)*j_max*T` 内缩是工程启发式，不是 OSQP
终止准则在物理单位下的严格误差上界。P 对角比不等于条件数，单次残差
也不能证明不可行。验收完成与收敛性能修复必须分别验证。
