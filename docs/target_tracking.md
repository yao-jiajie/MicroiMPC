# 内部目标跟踪与 MPCSolver

目标驱动接口：`MicroiMPC::updateTarget(q, v, a)` / Python `update_target()`。
输入为关节 rad、rad/s、rad/s²；Cartesian 目标仍由调用方通过 MORA IK 转换。
未提供 v/a 时按零处理。更新只校验并写入最新目标，不执行 MIR、QP 或场景查询。

```python
cfg = mim.MicroiMPCConfig()
cfg.reference_strategy = mim.ReferenceStrategy.MIR
cfg.mir.mode = mim.MirTrackingMode.DIRECT
motion = mim.MicroiMPC()
motion.configure(cfg)
motion.reset(initial_command)
motion.update_target(target_q, target_v, target_a)
step = motion.compute_step()  # 离线：等待内部参考、滤波并提交
```

`ReferenceStrategy.REGULATE` 使用目标位置生成 SGR 设定点，忽略目标 v/a；
`MIR` 使用目标 q/v/a，从已提交 command 状态刷新参考。MIR 的 DIRECT、
PREDICTIVE_FAST、PREDICTIVE_OPTIMIZED 均经过 MPC-CBF，不是 Ruckig 直出。
目标未更新时保留最后目标状态，不按墙钟无限外推位置。

## 所有权与时序

- MIR 由 `TargetReferenceGenerator` 的 C++ 工作线程独占；析构时停止并 join。
- 更新目标与提交 command 都唤醒参考生产；工作线程计算时不持有目标互斥锁。
- 目标/结果使用短临界区 mutex 和条件变量，**不是无锁或硬实时保证**。
- 参考带 target sequence、seed command sequence/time；过时目标结果不安装。
  控制层依据已提交窗口数偏移参考索引，异步窗口不保证首样本等于消费时 command。
- `configure/reset`、模型限幅修改需要停止控制循环，不与 update/step 并发。
- `computeStep()` 为离线阻塞便利入口；`RealtimeLoop` 启动前 warmup，运行中
  `prepareStep(false)` 只轮询参考，不等待 MIR。
- `prepareStep()` 不推进 command；发送成功后 `commitStep()` 提交同一解析 q/v/a。
  离线便利入口立即提交。重复或修改后的候选不能提交。
- 发送层不再用独立 MIR landing 覆盖 QP 输出；统一发送候选 jerk 的解析 cubic。
  发送周期必须等于 QP 控制周期。Regulate 的末端收敛由 QP 完成。

没有新 MIR 窗口时继续已有窗口；新目标尚无对应窗口时使用保持参考。
窗口耗尽时跟踪端点；`stale_after_s` 默认 0，显式设正值才检查参考年龄。
CBF 默认允许 slack，参考生成本身不构成递归可行性或连续碰撞安全证明。

提交的 command 是 QP 三次式的解析末端，不再做单分量截断：
`MPCSolver` 的位置/速度行带弦裕度、加速度行另扣求解器容差裕度
（`10 × max(eps_abs, eps_rel) × j_max × dt`），所以合法解落在盒内；
若求解器泄漏超过盒（例如未收敛的迭代），`computeStep()` 以 `kLimitViolation`
拒绝而不是修一个分量，发送侧解析门按 1e-3 相对容差复核 1 ms 采样。
`SafetyLimiter::clampCommand()` 仍作为独立工具保留（测试/绑定），不再在
运行时提交路径上调用。

## 低层接口与迁移

`PositionMpc` 已重命名为 `mpc::MPCSolver`（Python `MPCSolver`），头文件为
`microi_mpc/mpc/mpc_solver.h`，不保留旧类名。`MpcConfig/MpcOutput` 保留。

预采样轨迹仍可使用 `ReferenceStrategy.EXTERNAL_WINDOW` 和
`submitTrackReference()`，这是低层/离线入口，只保留最新一帧且不参与内部
目标生成。`MicroiMPCConfig` 不再有 `reference_policy` 字段；该枚举只作为
`runtime_status()` / `ControlStepResult` 的运行态诊断。
`setGoal()` 保留旧同步 Regulate 行为；MIR 策略下等价于 `updateTarget(goal)`。

当前离线主示例 `track_realtime.py` 已不再构造 MIR 源或提交窗口。
其他外部窗口实验脚本仍可通过低层接口运行。硬件启动、停止和连接管理继续使用
现有 `RealtimeLoop` / transport；没有额外引入第二套 MotionController 生命周期。
