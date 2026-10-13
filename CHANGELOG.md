## MicroiMPC 版本日志

工程标识：`microi_mpc`。版本号与 `CMakeLists.txt` / `include/microi_mpc/version.h` / `pyproject.toml` 对齐。

---

## V0.5.0

### CBF 行结点配置

- 默认结点配置：Safety ALL、硬 FIRST、Stoppable NONE、制动裕度 AFTER_FIRST；Decay FIRST、硬 NONE、制动裕度 ALL。CBF 总开关仍需显式启用；示例脚本可在默认值上覆盖实验配置。

- 新增 `KnotSelection::{None,First,AfterFirst,All}` 与 `CbfConfig::safety/decay`，统一选择活动结点、硬结点、初始制动裕度结点及 Safety 的 stoppable 结点；旧平铺字段（`enable_safety_rows`、`enable_decay_rows`、`decay_full_horizon`、`safety_policy`、`enable_brake_margin`、`enable_stoppable_rows`、`slack_weight_*`、`margin_*`）已从 C++ / Python API 删除。
- Safety 与 Decay 独立选择硬结点，软行恢复为每接触共享一个 slack；公共罚权重配置为 `cbf.slack`。硬行不连接 slack 列，全硬 Safety 不会锁硬软 Decay。保留汇总 `max_slack`，删除独立 slack 原型的分项输出；变量数为 `dof*horizon+max_rows`。
- 删除 `brake_delay_s` 与 CBF 延迟距离项。Stoppable 实验改为绑定优化速度的冻结法向加速度距离线性上界，保留几何裕度；不声明 jerk 可停或递归可行性。

**版本定位：** 把不在 QP 决策空间里的运动写进制动裕度。动态刚体的世界 twist、分实例对方臂的解析关节速度，作为外生间隙导数 \(b=\partial h/\partial t\) 进入相对闭合速度、安全行与 decay 行；统一 12 轴接触两侧都已受控，不再加一次。同期修正 MIR 预测时间基：内部控制步长与采样周期都等于控制周期，并露出实际预测时间。这是对局部工程模型的补全，不是动态避碰的不变性证明。自动激活半径、速度过期和 command/model 非恒等速度映射尚未做。

### MIR 1.4 realtime 适配

- MIM 的硬依赖升级为 `microi_ruckig >= 1.4`，实时跟踪配置改为秒制 `look_ahead_time`、`adaptive_horizon` 和 `max_iterations`。
- MIR 默认策略为 `PREDICTIVE_OPTIMIZED`，MIM 的 `MirRealtimeSource` 与内部目标跟踪均默认 optimize；新增 `PREDICTIVE` Kalman 预测模式。
- `DIRECT` 保留 direct Ruckig 语义，通过 Fast 模式使用零预测时间；旧的 `look_ahead_cycles`、`reactiveness` 和 `optimized` 配置已移除。
- 本地 wheel 的运行库打包显式使用配置选中的 MIR 库及依赖路径，避免 MORA 的旧加载路径引入同名旧版 MIR。

### 外生相对运动

- **动态帧带 twist**：`DynamicObstaclePose` 增加世界系线速度与角速度，线速度对应所提交位姿原点；见证点速度为 \(v+\omega\times(p-o)\)。Python 条目必须是 `(id, transform, world_v, world_omega)`。非有限 twist 与非有限位姿一样被拒绝。快层不对低频位姿做差分，也不按墙钟外推位姿；速度一直保持到下一次更新，新鲜度由调用方负责。
- **分实例对方臂速度**：`setExternalRobotJoints(index, q, velocity)` / Python `set_external_robot_joints(..., velocity_rad_s)` 必须带同一快照的解析 \(\dot q\)。非受控臂的法兰工具保留 mount-link 元数据，接触速度用该安装 link 的点雅可比投影，几何仍由 MORA 持有。这些列不进入 QP 梯度。统一 12 轴拒绝该外生接口。`enable_external_motion` 只开关这项行为，不恢复旧的无速度调用。
- **相对制动裕度**：`CbfRow::external_h_dot_m_s` 为有符号 \(b\)。闭合速度改为 \(v_{\mathrm{rel}}=-\nabla h^\top v_{\mathrm{cmd}}-b\)，只对 \(\max(0,v_{\mathrm{rel}})\) 扣 \(v^2/(2a_n)+v\tau\)。本臂静止、障碍迎面接近时不再是零裕度；本臂退得比来速慢时仍扣剩余闭合速度。静态环境 \(b=0\)，原公式不变。
- **预测行**：安全下界增加 \(-b\,t_k\)（来速为正时收紧）。decay 增量是 \(-b\,\mathrm{d}t\,[1+\gamma(k-1)]\)，不把安全行的 \(-b\,t_k\) 原样抄过去。`min_predicted_h` 使用同一 SCP 锚点与外生时间项。SCP 重锚后按新见证点重算 \(b\)；soft-min 用与梯度相同的权重聚合 \(b\)。
- **演示**：`ball_track_demo.py`、`dual_arm_common.py`、`dual_arm_logistics.py` 传入同一时刻已提交的 \(q/\dot q\)，不再先把对方位姿往前推一截再叠加外生位移。
- **尚未完成**：激活距离仍由调用方配置，不会按来速自动加大；速度没有过期策略；command→model 非恒等时速度仍走位置转换，未用映射导数。设计与验收边界见 [relative_motion_cbf.md](docs/relative_motion_cbf.md)。

### MIR 预测周期

- **控制步长与采样周期对齐**：两者都设为控制周期。此前只改 `sampling_time_step`，预测仍乘 MIR 默认 `control_time_step=0.01`。
- **诊断**：`MirRealtimeSource::diagnostics()` 报告实际预测时间、P2P 时长和预测位置，reset 或失败后无效。`ControlStepResult` 增加 `nominal_velocity` / `nominal_acceleration` / `nominal_jerk`，以及 `mir_prediction_time_s` / `mir_diagnostics_valid` / `mir_segment_duration_s`。单窗 `nominal_error_rad` 小只说明位置端点贴近当前参考样本。
- **运行时整理**：`prepareStep()` 为同步主入口，旧 bool 重载仅作弃用包装；Regulate 每周期只生成一次参考；configure / reset 清空 MIR 诊断。发送前的 prepare / gate 失败不再把 command 写回未提交状态，只有 send/ACK 成功后才 commit。
- **追球对照**：`tools/probe_ball_prediction.py`；demo 按命令窗末时刻比较球状态。测量见 [experiments.md](docs/experiments.md) §8.19。

### 碰撞几何

- **臂与 MRMP 一样用 `kMixGroup`**：`SceneLoader` 和 `RobotModelAdapter` 按 URDF 声明的每个 `<convex>` 块装连杆，不再用 `<convex_hull>`（`_cvx`）单壳。工具本来就是 `kMixGroup`，静态障碍仍是声明的 `<convex>` 块。`GetLinkIndexFromObject` 能从凸块回到所属连杆，CBF 行的 link 下标不变。

### 参考运行时

- MIR 在控制线程同步生成。窗口含样本 0 锚点，QP 用样本 1；外部窗口只在 commit 后前进。默认 QP 后端是 PIQP。`realtime.py --strategy regulate|psf` 是唯一实时入口。

### 安全策略

- `hard_cbf` 换成 `CbfSafetyPolicy`。默认全程可松弛；`STEP1_EXACT_HARD` 只去掉第一拍安全行的 slack，后面和 decay 仍可松弛，不是可停集；`FULL_HORIZON_HARD` 全程锁零。
- **几何硬行与制动裕度分开**：`STEP1_EXACT_HARD` 的首步安全行用未扣刹车距离的几何净空；远期软安全行和 decay 仍用 brake margin。SCP 与 soft-min 各存一套几何锚点和一套裕度锚点。首步硬下界不再按可达性截断，几何上不可行就拒绝。SCP 每个预测结点只查询一次，已有 `pair_key` 的行按同一接触对重锚。
- 自碰撞激活距离默认 0.25 m。
- MIR 在种子已停在目标上时把舍入速度清零。`realtime.py` 顶部选策略；双臂示例可按预设 case 跑。

---

## V0.4.0

**版本定位：** QP 求解器换代与安全验收收紧，以及目标闭环的无状态 PSF 运行时。Clarabel 从可选实验路径变为**产品默认**（`solver_eps_abs = 1e-6`，带 `clarabel_time_limit_s` 墙钟上限），新增 vendored **PIQP** 后端（`QpBackend::kPiqp`，原生双边行约束，无锥行翻倍）；OSQP 回到系统依赖并保留为热启动对照。运行时从 Track/Fallback 状态机彻底转为**无状态 PSF 安全滤波器**（内部 MIR 工作线程 + `updateTarget`），候选解由独立的物理验收决定能否执行，并支持**冻结被拒 QP 重放**定位；慢线程 `MirRealtimeSource` 支持运动目标，Track 代价默认对齐 `track_realtime`。库级默认轴数被移除，活动轴数一律来自模型。本版含 API 破坏性变更。

### QP 求解器

- **Clarabel 成为默认后端**：`QpBackend` 默认 `kClarabel`，`thirdparty/Clarabel.cpp`（v0.11.1 + Clarabel.rs + `cargo vendor`）常编、静态链接；删除 `MICROI_MPC_BUILD_CLARABEL` / `MICROI_MPC_HAS_CLARABEL` 宏。`solver_eps_abs` 默认 `1e-6`（Clarabel 的 `tol_gap_abs/rel`、`tol_feas`）；`solver_eps_rel = 1e-4` 仅 OSQP 使用并维持 QP 内缩量级。
- **Clarabel 墙钟上限**：`MpcConfig::clarabel_time_limit_s`（0 = 不限）映射 `settings.time_limit`；超时返回失败，不会返回 capped 候选。
- **PIQP 后端（新）**：vendor `thirdparty/piqp` v0.6.4（header-only C++ + 模板实例化，无 Rust），`mpc::PiqpSolver` 把 `l ≤ A x ≤ u` 一行映射为一条 range row，双端开界的 parked 行在 setup 前删除。实测 dual12d mean 11.0 / p99 14.8 ms、dual6d 每 QP 4.2 ms（对照 Clarabel 16.4 / 20.9 与 7.1–8.0）。
- **OSQP 回到系统依赖**：`find_package(osqp)`（系统 / vcpkg），删除 vendored `thirdparty/osqp`、`thirdparty/qdldl` 与 `MICROI_MPC_USE_BUNDLED_DEPS`。
- **eps 扫描工具**：`tools/benchmark_solver_eps.py`，对 example 场景逐后端扫 `solver_eps_abs`，输出求解时间、未收敛窗、jerk 出盒、slack 与最小 barrier。

### 候选解验收与诊断

- **物理验收取代「求解成功即执行」**：新增 `safety::checkAnalyticState` / `checkCubicSegment`，runtime 提交与 1 ms 发送 gate 共用同一物理比较容差；恒 jerk 段检查端点及内部极值。MPCSolver 对原始解与 jerk 裁剪后解计算逐行物理残差，硬 q/v/a/j 行越界即拒绝。
- **soft CBF 的 post-clip slack 修复**：jerk 裁剪后只对 soft CBF slack 做最小非负修复，不修改执行 q/v/a；hard CBF 不允许 slack 掩盖硬运动学行。
- **runtime 不再单分量截断**：删除提交路径上的 `SafetyLimiter::clampCommand`（保留为独立工具），提交即 QP 验收通过的解析端点。
- **被拒 QP 快照与重放**：C++ `captureFirstRejectedQp()` / `replayRejectedQp(backend, max_iter, tol)`，Python `capture_first_rejected_qp` / `has_rejected_qp` / `replay_rejected_qp`；可在同一个冻结 QP 上对比 OSQP / Clarabel / PIQP。
- **后端专项测试**：`tests/test_qp_backends.cpp` 覆盖默认值、三后端 regulate 落点一致、深度 soft barrier 由 slack 解决、IPM Solved 而非 capped、Clarabel 时间上限；断言 ADMM 专属行为的测试显式固定到 OSQP（`test_support.h::osqpConfig`）。

### 参考与运行时

- **无状态 PSF**：删除 `StoppableBackup`、`ExecutionState`、`ControlMode` 及 Track/Fallback 状态机；`computeStep()` 是 CBF 行 + 四阶限幅盒的预测安全滤波器，参考缺失/过期时用 SGR 可停车设定点。
- **目标闭环**：`MicroiMPC::updateTarget()` + 内部 MIR 工作线程，`ReferenceStrategy::{kRegulate,kMir,kExternalWindow}` 是唯一选择器（`reference_policy` 退化为只读诊断）；发送路径 prepare/commit，`RealtimeLoop` 仅在发送成功后提交。
- **`MirRealtimeSource`**：包装 MIR `RealtimeSignalTracker`。慢线程喂观测目标 $(q,v,a)$ 与最后已发 command 状态，采样出 `NominalWindow` 经只保留最新一窗的邮箱进入 PSF。`reactiveness=0` 为 MIR 的 direct Ruckig 行为，`optimized=true` 走 `RealtimeTrackingMode::Optimized`。Python：`MirRealtimeSource` / `MirRealtimeSourceConfig`。demo：`example/python/ball_track_demo.py`（双臂各追一球，`--mode ruckig|fast|optimize`、`--compare`）。
- **Track 代价默认**：`weight_track_velocity` / `_acceleration` / `_jerk` 默认 5 / 1 / 0.1（位置仍用 `weight_tracking=100`），与 `track_realtime.py` 配方一致。
- **双臂演示统一走 PSF + 内部 MIR**：`dual_arm.py --mode 6d/12d` 与 `dual_arm_logistics.py` 只调用 `update_target`/`compute_step`，删除外部 `MirNominalSource`、`submit_track_reference` 与 caller-side replan/slack 停线；新增 `--reference` 与 `--backend` 选择。
- **SCP CBF 重线性化**（默认关）：`CbfConfig::scp_iterations` / `scp_stride`；大于 1 时对受约束结点用上一趟预测位形重查 MORA 并重解。流程见 `docs/scp_pipeline.md`。
- **双臂速度盒**：示例把 URDF v/a/j 按 `SPEED_SCALE` 一次缩放，MIR `speed_scale` 保持 1.0，避免双重时间膨胀。
- **双臂演示（物流 / 双球）**：`dual_arm_logistics.py`（两臂同时出发、到达即接下一段）；`ball_track_demo.py` 两实例 PSF + 每窗 `set_external_robot_joints` 刷新对臂位姿。`scene_viz` 允许 `--track` 与 `--dynamic` 同开，Left/Right 同步步进两臂轨迹和动态球。

### 模型轴数

- **移除库级默认轴数**：删除 `constants::kNumArmAxes`；`JointLimit::dof` 默认 0（未设置），活动轴数一律来自加载的模型。`kC12aAxes` 是机型属性、`kAgilebotAxes` 是线协议帧、`kMaxAxes` 仅作 `JointPosition` 存储容量。
- **按 dof 运行**：`realtime_loop` 填充、`estimateDelaySamples`、`rrt_planner` 的 MORA 数组与权重、trajectory CSV、Python 绑定全部按 `dof`；`writeTrajectoryCsv` 必填 dof，`mirPlanCsv` 从 `limit.dof` 派生。
- **Python API**：删除 `constants.NUM_ARM_AXES`（改用模型 dof 或 `AGILEBOT_AXES`）；关节输入接受 1..`MAX_AXES` 个元素；`JointLimit` 属性按 `self.dof` 返回；planner goal / plan 数组按模型 dof。

### 构建与工程

- `thirdparty/` 收敛为 Clarabel + PIQP + `README.md`（版本与升级步骤）；OSQP/QDLDL 不再 vendored。
- 修复 sdist → wheel 链路：cargo `BYPRODUCTS`、随包提交 `Cargo.lock` 与 vendor 配置、补齐被 `.gitignore` 漏掉的 vendored 文件、锚定 `sdist.exclude`；CI 按需安装 Rust 1.75（USTC 镜像）。
- 全仓库 clang-format（`.clang-format`，排除 `thirdparty/`）与 `ruff format`。

### 破坏性变更

- 默认求解器由 OSQP 变为 Clarabel，`solver_eps_abs` 默认 `1e-4 → 1e-6`。
- 删除 `constants::kNumArmAxes` 与 Python `constants.NUM_ARM_AXES`；`JointLimit::dof` 默认由 6 变为 0。
- `writeTrajectoryCsv` 的 `dof` 由默认参数改为必填。
- `estimateDelaySamples` 新增必填 `dof` 参数。
- 删除 `MicroiMPCConfig::reference_policy` 配置入口（改为只读诊断）与 `SafetyLimiter` 的 runtime 调用。
---

## V0.3.0

**版本定位：** 移动参考执行与安全回退，以及 12 轴统一双臂。`Regulate`（SGR）行为不变，新增 `Track`：MIR 名义窗口经只保留最新一窗的邮箱进入快层，每窗从实际提交末端验证 `StoppableBackup`，过期 / 耗尽 / 超预算进入 `Fallback`；`MirNominalSource` 在慢线程从最后已发 command 状态生成窗口，安全仍归 CBF 与备份验证。同时纠正「控制柜对速度 / 加速度做限幅校验」的误区：它们只作控制前馈，状态写回一律用常 jerk 三次式解析值。Track 默认关闭。快层从编译期 6 轴泛化为按模型 dof 运行：`JointLimit::dof` 驱动 MPC / SafetyLimiter / CBF 行的维度，`JointPosition` 容到 12 格；一个 `MicroiMPC` 可同时驱动两台臂，多臂场景、双臂 P2P 演示与 MORA 多臂回放同版交付。

- **12 轴统一双臂**：`kMaxAxes=12`、`JointLimit::dof`、`PositionMpc` / `SafetyLimiter` / `CbfConstraintBuilder` / `CbfRow` 按 dof；新增 `RobotModelAdapter::loadDualFromUrdf`（两个 `SpecialRobot`、命令向量左臂 0-5 / 右臂 6-11）；`SceneLoaderOptions::drive_all_arms` 让一个 `MicroiMPC` 同时驱动两台臂，`CollisionQuery` 的臂-臂 CBF 行给出一行含 +J_left / −J_right 两个 Jacobian 块（MORA 的 active×other 有符号距离通道）；`mirPlan` / `mirPlanStates`、`MirNominalSource`、`StoppableBackup`、`regulateSetpoint`、`ReferenceValidator` 按 dof，`writeTrajectoryCsv` 支持 12 列块；`MicroiMPC.loadDualArmModel`、`load_scene(drive_all_arms=True)`、`JointLimit.dof`、`command_position()` 等返回 12 格（前 6 轴兼容，padding 为 0）；单臂 6 轴行为与全部既有测试不变。
- **多臂场景装载**：`Scene` 增加 `arm_device_ids` / `robots` / `controlled_arm_index`；`loadScene` 一次装载全部 `devices.robot_arm`，`SceneLoaderOptions::controlled_arm_index` 选择受控臂，非受控臂 `DeactivateRobot` 但保留在同一 `PlanEnvironment`（MORA `kOtherRobot`，CBF 以真实几何看到另一台臂），工具按父臂挂载（其他臂的工具留在其机器人上作为环境几何）。机器人底座改用 `coord_design_transformation` + `Robot::SetBaseTransform`（MORA 不读 URDF world joint 的 origin）。
- **每窗伙伴臂位形**：`CollisionQuery::setExternalRobotJoints()` / `MicroiMPC::setExternalRobotJoints()`，要求在同一线程、`computeStep()` 前调用。
- **诊断**：`barrierAt` / `barrierClearanceAt` / `clearance_at` / `barrier_clearance_at` 报告最近对 `h`、真实距离与 pair；`SceneInfo` 暴露 `arm_device_ids` / `controlled_arm_index`。
- **双臂 P2P 演示与 MORA 回放**：`example/python/dual_arm.py` 三种执行方式：`--mode direct`（12 维直连基线，中途穿深 −32 mm）/ `6d`（两实例 Track + 事件重规划，到达 +28.7 mm）/ `12d`（统一 12 轴单 QP，到达 +45.4 mm），另有 `--reference track|sgr`、`--no-cbf`、`--bench`、`--viz`；`assets/dual_demo`（两台 C12A，间距 0.8 m）。`microi_mpc_scene_viz` 新增 `--track ID:file.csv`（可重复）：所有 `--track` 路径组成同一条 indexed track，`PathTrackingHandler` 每步同时驱动全部 robot id，双臂/多臂动画严格同步；HUD 余量先把伙伴臂按同一列写入 `setExternalRobotJoints` 再查询，显示的是真实场景 `h`；`--seek N` 可从第 N 个采样打开（离线截图/定位），Left/Right 仍同步步进全部机器人。
- **CBF 默认 stride 4**：`CbfConfig::constrained_step_stride` 默认由 2 调为 4（16×16 扫描下 1/2/4 无平滑差异，4 省求解时间）；示例路径本来就显式用 4。
- **测试**：`DualArmSceneTest`（场景装载、臂间 CBF、共享区 runtime 互斥）、`DualArm12dTest`（几何一致性、双臂 Jacobian 块、无 CBF 穿深 / 有 CBF 到达）。

- **MIR 1.3 采样**：`mirPlan` / `mirPlanStates` 的停留改走 `insertStandingSegments`（不再在采样后补静止点），采样显式用 `SamplingMode::Continuous`（全程均匀 dt 网格，末点必采）。硬依赖升到 `microi_ruckig` ≥ 1.3。
- **RRT 多点连续通过**：`MirPlanOptions::optimize_intermediate_states`（Python 同名参数）允许 MIR 固定 RRT 路点位置并时间优化中间点速度/加速度；默认关闭以保留既有 rest-at-via 行为。示例 `rrt_track_pipeline.py` 走逐点参考 + settle 切换：`SETTLE_RAD` / `SETTLE_VEL`（速度带）/ `SETTLE_PACKETS` / `SETTLE_MAX_STEPS` 可配，终点另有更严的 `SETTLE_GOAL_RAD` / `SETTLE_GOAL_VEL`；`mir_plan*` 绑定补上 `goal_velocity` / `goal_acceleration`（带速度参考用）。
- **CBF 制动延迟默认 0**：`CbfConfig::brake_delay_s` 未标定不再占 50 ms；有反馈后写入实测 `servo_delay_s`。刹停距离项仍按当前接近速度扣除。
- **运动学字段去掉 SI 后缀**：`position` / `velocity` / `acceleration` / `jerk`（及 `next_command` / `next_jerk`）不再带 `_rad` / `_rad_s`；单位仍是库 SI，度相关名字（`wire_degrees`、`JointWireUnit::Degrees`）保留。

### 代码清理（行为不变）

- **修 Python 枚举漏项**：`ErrorCode` 绑定补 `INFEASIBLE`（两个 planner 都会返回该码），C++ / Python 两侧不再漂移。
- **删死代码**：`MicroiMPC` 只写不读的 `last_active_cbf_rows_`、`StateEstimator` 的 `has_servo_` / `servo_time_stamp_ms_`、`AgilebotRealtimeClient::session_stamp_`、`RealtimeLoop` 收尾不可达块、`estimateDelaySamples` 不可达分支。
- **合并重复**：关节向量 `jointMaxAbsDiff` / `jointMaxAbsValue`（4 份局部实现→1 份）、`regulateHorizonSeconds`、动态障碍邮箱尾部、CollisionQuery 初始化守卫、后向差分公式、`rowsOppose` / `gradientNormSq`（stall 信号与 soft-min 共用）、soft-min 单趟权重、RRT via 走行累计、MIR 空计划兜底、OSQP q/l/u 拷贝、bindings 的 `MirPlanOptions` / `SceneLoaderOptions` 构造、NNG RPC 往返。
- **可读性**：`position_mpc` 诊断/钳位改 Eigen 表达式、零空间 P 恢复路径合一；`jbt_c12a_limits` 改 `std::copy`；硬编码 6 / 端口 / `0.064` 改常量；新增 `constants::kPi` 统一 pi 字面量。

### Track 移动参考与安全执行（默认关）

- **移动状态参考 QP**：`MpcConfig::reference_mode = ReferenceMode::kTrack` 把参考从静止 $q^\star$ 扩为逐窗 $\{q_{r,k},v_{r,k},a_{r,k},j_{r,k}\}$：位置/速度/加速度偏差进代价（`weight_track_velocity` / `weight_track_acceleration`），jerk 项改写成相对 $j_{r,k}$ 的偏差，终端跟踪 nominal 而非强制 $(v_N,a_N)\to0$。`kRegulate` 默认不变。
- **参考准入**：`reference::NominalState` / `NominalWindow` + `ReferenceValidator`——有限、四盒、采样时间与状态一致（按 jerk 界推 Taylor 残差）、sequence / source time 严格前进；`NominalReferenceMailbox` 为单生产者单消费者、只保留最新，旧窗丢弃计数、零 source time 由邮箱打单调时钟。
- **慢线程名义源**：`NominalSource` 接口 + `MirNominalSource`（内部 `mirPlanStates`，从最后已发 command 状态接续；MIR 不读障碍、不改 `CommandState`）。
- **`StoppableBackup`**：从任意 $(q,v,a)$ 解析给出刹停点（先把当前加速度以 $j_{\max}$ 收到 0，再按 jerk 限制停），推演由 MIR 生成并验证（四盒、终止静止、时长上限）；候选推演是回退集的内近似，不声称任意盒内状态可停。
- **运行时模式机**：`ControlMode::{Regulate, Track, Fallback}` + `TrackConfig`（deviation budget / stale / `verify_backup` / 可选碰撞步长）。Track 每窗从已发 command 状态推进一个样本；每窗用实际将发送的 cubic 末端生成并验证 backup，失败则拒绝该窗、改用回退；参考过期、偏离超预算进 `Fallback`，执行已验证制动（无可用推演时按 SGR 可停保持），只有从 command 状态重接续的新窗才回到 Track。**参考走完是正常结束**：在窗口末端落地并继续跟踪该端点直到 command 收敛，不是故障回退；`stale_after_s = 0` 关闭过期停机（预计算窗口在被走完前一直有效）。`ControlStepResult` 增加 `backup_message` 诊断。
- **参考策略与执行状态拆分**：运行时状态从单一 `ControlMode` 改为正交两维——`ReferencePolicy::{Regulate, Track}`（参考策略）与 `ExecutionState::{Following, Deviating, FallbackBraking, Held}`（安全执行状态）。`Fallback` 是执行状态而非第三种参考：制动期间保持 Track policy，制动走完进 Held 等待重接续；`Deviating` 显式表示屏障激活但偏离仍在预算内。新增 `MicroiMPCConfig::reference_policy`（权威配置项，configure 统一推导 `mpc.reference_mode` 与 `track.enabled`，旧双开关仍兼容解析并提示弃用）、`RuntimeStatus` 与 `reference_policy()` / `execution_state()` / `runtime_status()`，`SegmentDiagnostics` 增加 `reference_policy` / `execution_state`；`ControlMode` / `control_mode()` 保留为有损兼容视图。控制算法与数值行为不变。
- **`StoppableBackup` 容忍求解器容差**：QP 在求解容差内停下时，提交末端可能微微出 v/a 盒（`start_box_tolerance`，默认 1e-3 相对量），此时把初始状态夹回盒内继续验证，而不是把数值毛刺当成域外状态拒绝。
- **`SafetyLimiter` 修正**：一步盒改用常加加速度（jerk）模型下的精确区间（$vT+\tfrac12 aT^2\pm jT^3/6$）。旧式 $aT^2\pm jT^3$ 的下沿在 $a>0$ 时会截掉 QP 刚证明可行的 cubic，导致每次被夹的窗都退化成位置后向差分状态提交；Track 短周期下这会显著拖慢跟踪。
- **Python 绑定**：`ReferenceMode` / `ControlMode`（兼容视图）/ `ReferenceRejectReason`、`TrackConfig`、`NominalState` / `NominalWindow`、`MirNominalSource`、`MicroiMPC.submit_track_reference` / `track_reference_diagnostics` / `control_mode`，以及 `ControlStepResult` 的 `mode` / `nominal_error_rad` / `backup_valid` / `reference_sequence` / `reference_age_s`；参考策略与执行状态：`MicroiMPCConfig.reference_policy`、`ReferencePolicy` / `ExecutionState` / `RuntimeStatus`、`MicroiMPC.reference_policy` / `execution_state` / `runtime_status`，以及 `ControlStepResult.reference_policy` / `execution_state`。
- **测试**：C++ 新增 `test_nominal_reference` / `test_stoppable_backup` / `test_track_mode` / `test_microi_mpc_track`；Python 新增 `test_track_bindings` 与 `example/python/track_realtime.py`。`Regulate` 配方与既有断言保持原行为（Python 墙测试对齐 `test_cbf_mpc.cpp` 的容差与 slack 权重，消除 200 迭代截断造成的假穿墙）。
- **状态写回与发送校验统一使用解析状态**：控制柜对速度 / 加速度只作控制前馈、不做限幅校验，`computeStep()` 在限幅修正后不再退化到位置后向差分（会滞后半个窗并丢掉加速度），一律写回常 jerk 三次式的解析末端状态；发送校验直接检查待发 frame 的 q/v/a/j，删除位置三级差分链与 `limit_margin`。

---

## V0.2.0

**版本定位：** 两步走向快/慢分层的中间站——**离线 RRT 慢层**落地，QP 快层不动。`RrtPlanner` 包 MORA RRT-Connect，在 `PlanEnvironment::Clone()`（与快层场景不共享可变状态）上解出关节路点链；`walkViaChain` 把链逐个路点投给快层（`setGoal` + `computeStep` 到停稳再下一个），使机械臂绕过障碍而不是停在局部最小点上。同步修掉两处上柜隐患：收尾等待按「ACK = 入队不是播完」重做；RRT 固定种子改用 `kFixLifeLong`（`kFixSeed` 进程内不可复现）。另有一个**默认关闭**的零空间次级 cost 实验旋钮（实验结论：6 轴无实测收益）。

### RRT 慢层（离线）

- **`planner::RrtPlanner`**：configure / loadScene / setGoal / plan。包 MORA `RRT` solver：`PlanProblem` 的 env 取场景的 `PlanEnvironment::Clone()`；起终点与路点过位置盒 + `CollisionQuery` 净空校验，穿透即 `kInfeasible`。输出简化路点链 + `min_clearance_m` / `path_length_rad` / `solve_time_ms` / `direct_connect` / `sampled_nodes`。
- **参数面与 universalplanningandcollision 的 `MotionPlanP2P` 对齐**：`safe_distance_m`、`expand_step_size_rad`、`connect_progress_angle`、`reward_local_sampling_probability`、`gaussian_sampling_radius_rate`、`sample_in_informed_set`、`number_of_multithreading`、seed；另暴露 MORA 侧其余旋钮（离散校验角/距离/**时间**分辨率、`check_order`、`move_type`、`joint_step_size_limit`、`post_check_trajectory`、`batch_size`、`joint_weight`、`lazy_validation`、4 个 `sanity_check_*`、`dump_detail_info`、serialize、logger level）。全部 `configure()` 校验 + 映射（`src/planner/rrt_planner.cpp`），旋钮地图见 [tuning.md](docs/tuning.md) §1。
- **固定种子可复现**：`seed_mode = kFixed` 映射 MORA `kFixLifeLong`（同 seed 每次同树；`kFixSeed` 进程内逐次不同，参考实现靠种子区段步进补偿）。
- 默认值取 C12A 已验证组合（connect 角 π、reward 0）；参考实现的 2π/3 + 0.6 作为选项暴露，实测会解出贴壁更紧的 4–5 via 路径（slack 1.16 mm 越线）。

### 路点链走行

- **`planner::walkViaChain`**：逐个路点 `setGoal` → `computeStep` 到每轴进入 `kGoalSettleRad` 再投下一个；`max_slack > kBarrierHoldM` 或超步数中止并报路点号；可选逐步 `barrierClearanceAt` 记录真实净空。调用方编排，快层仍是纯 SGR。
- **示例**：`example/rrt_regulate.cpp` 与 `example/python/regulate_realtime.py`（`USE_RRT=True`；RRT → preview → `scene_viz` 三轨：MIR 直线 / RRT 链 / 实际命令 → 可选上柜）。Python 上柜走**单条线上会话**：`on_segment` 在 0.05 rad + 慢窗条件（0.03 rad/窗）下交接 via，先于 loop 自身 0.01 rad settle 至少一窗，避免会话在 via 上被 settle 截断。
- **三个必须同步的旋钮**（roadmap §8.2，踩坑实录）：规划余量 = 快层气隙（装载点距壁 5.6 mm，两端配 5 mm）；离线走行也用柜上配方（16 ms × 16，4 ms × 16 下整臂爬行 ~1 mrad/s）；两端装同一份场景（快层 `load_flange_tools=True` 会把臂挡在目标前 ~0.5 rad）。

### 上柜收尾 drain

- ACK 只表示**入队**不是播完：发 last_fragment 时上一段可能还没播，只留一窗会掐掉最后 1 ms 点、柜报 `Motion-2008` / `Servo-2024`。
- `RealtimeLoop` 收尾改为：开反馈时轮询 `FeedbackJointState.time_stamp` 越过最后发出的采样即证明播完、提前结束（实测 ~9 ms 内返回）；无反馈按 `drain_after_last_s`（默认 60 ms ≈ 上一段 + 本段 + 余量）计时等满。`--replay-deg` 同样 3 窗。Python 示例的 +3 s 保留为冗余上界。

### 零空间逃逸实验（默认关）

- **`SgrConfig::enabled`（默认开）**：关掉则每窗瞄准裸 `setGoal()`，不再做 `regulateSetpoint` 截断，`RealtimeLoop` 也不再切 MIR 着陆。这是 regulate.md §3 的过冲对照，不是上柜配方。
- **cost**（`MicroiMPCConfig::nullspace_cost`，`enabled` / `gain` / `tangent_step_rad` / `yield_band_rad` / `preferred_position_rad`）：SGR 设定点**不动**，QP 代价加有界切向次级项 `(β/2)Σ_k‖P_G(q_k−q_0)−d_⊥,k‖²`（$G$ = 本窗强制行梯度，$P_G=I−G^\dagger G$；PSD，保持凸性）。实现：稠密耦合块构造期预留结构零、逐窗改写 P 并 `updateMatrixValues`（每窗重分解）；无强制行/靠近目标时整项淡出。**实验性；默认关。**
- 基于可停点镇定的 **bias** 机制（`NullspaceEscapeConfig`）曾实现过：实测有害（设定点跳变 82–88 mrad、有限障碍上 safety-stop / timeout）且逐轴可停夹取破坏投影正交（文档有反例），**已删除**；教训见 [sgr_nullspace_escape.md](docs/sgr_nullspace_escape.md) §6.1。
- 完整分析（问题 / 机制 / 注入点 / 纯 cost 推导 / 实现）在 [sgr_nullspace_escape.md](docs/sgr_nullspace_escape.md)。
- **实验结论（experiments.md §19/§20）**：① park→load 正面阻挡：baseline / cost 全部在 ~103–150 窗触发 1 mm slack 安全停止；cost 的设定点跳变与 baseline 相同、solve mean +18%（max 4.07 ms 仍在 16 ms 窗内），β=500 沿墙切向滑 150 窗但进度更差——**切向滑发生了，方向没人选**。② 有限箱挡在无阻挡直线上（方向来源扫 7 个候选）：**baseline 全部 settled**（被动切向滑已覆盖有限障碍），cost 无实测增益。单个正面阻挡实验不能证明切向绕行数学上无解；缺的是方向选择与全局到达保证。**6 轴 C12A 上 cost 没有实测收益场景**；保留只作研究接口（7 轴冗余解析方向预留），默认保持关，到达能力由 RRT 换边提供。

### 关键实测

| 项 | 数字 |
| --- | --- |
| park→load RRT（直线深穿 37 mm 的对） | ~30 ms、3 via、路径 2.93 rad、min clearance 5.6 mm |
| RRT → SCM 全链走行（5 mm 双端气隙，16×16） | 631 步 ≈ 10.1 s，终点误差 8.85 mrad（< 10 mrad settle），全程无穿透，slack ≤ 0.95 mm |
| 收尾 drain（无反馈 / 反馈证明播完） | 60 ms 计时 / < 30 ms 提前结束 |

### 已知边界（0.2.0 未做）

| 项 | 卡点 |
| --- | --- |
| 规划线程 + via 邮箱 + 停滞触发 | 0.3.0；离线链已在，运行时走行仍由调用方编排（`docs/threads.md`） |
| 柜上 RRT | `RealtimeLoop` 未接规划；0.2.0 走行是离线 `computeStep` |
| 动态障碍参与规划 / RRT 重规划 / 经验库 | 规划层只看静态场景 clone |
| 零空间次级 cost | 6 轴无实测收益（experiments §19/§20）；仅 7 轴冗余解析场景保留为实验方向 |

---

## V0.1.0

**版本定位：** 手眼协同关节空间运动库的首个版本。在 JBT（Agilebot GBT）C12A 上以**可停目标镇定（Stoppable-Goal Regulation，SGR）**下发 1 ms 关节位置流：每个播放窗（16 ms，前瞻 256 ms）求一次常 jerk QP，跟踪层 CBF 保证不穿障——CBF 打开时整个栈称为 **SCM（SGR-CBF-MPC）**；笛卡尔目标先经 MORA 逆解成关节目标，障碍读 MORA 环境快照。固定形状/数量的动态障碍可在运行中通过只保留最新的位姿邮箱更新世界位姿。真机入口 `example/regulate_realtime.cpp`（Python 封装 `example/python/regulate_realtime.py`），按保持包 → 离线 1 ms 重放 → 短程 Regulate → 开 CBF 四步验收在柜上跑通。产品边界见 `docs/product.md`，算法正文见 `docs/regulate.md`。

### 引导与 QP

- **SGR（可停目标镇定）**：无时间轴。每窗把目标投到 jerk 可停集合（`restReachableInterval` 按 v/a/j 三盒闭式求解）再写进目标函数，终端 \((v_N,a_N)\to 0\)；反向速度时锁当前命令。未截断的「远目标灌满窗口」会过冲并穿透，改问题形式而不是调权重（`docs/regulate.md` §3）。
- **窗口常 jerk QP**：决策量 = 未来 \(N=16\) 窗的常 jerk；OSQP 内部 \(\tilde w=w/j_{\max}\)，解完钳回 \([-1,1]\)。位置/速度结点盒带 chord margin，出 QP 后 `SafetyLimiter` 四盒求交一次夹（位置 > 速度 > 加速度 > jerk）。
- **播放窗与发送**：柜上默认一包 **16×1 ms**，QP 窗 16 ms、$N=16$、前瞻 256 ms；`MpcConfig` / `MicroiMPCConfig` 默认周期同步为 16 ms，离线参考采样仍默认 4 ms。16 ms 让控制器每窗重新瞄准，并保留足够的求解、三次式填充 和校验预算。
- **着陆**：剩余行程最长的轴进入可停集后，一次 `mirPlanStates` 排出着陆轨迹播完，不再重新瞄准。
- **求解器**：默认代价 `weight_tracking=100`、`weight_jerk=1`、`weight_velocity=weight_acceleration=0`；默认容差 `solver_eps_abs/rel=1e-4`，迭代上限 200，polish 默认关（1 ms QP 窗不能使用该容差）。重复测得未收敛率 4.1%、mean 3.27–3.28 ms、peak 5.82–6.45 ms。解完仍把 jerk 截回极限内；诊断新增截断前的 w/j_max 读数（`max_w_tilde` 等）。

### 碰撞与 CBF

- 几何合同 \(h=d-d_{\mathrm{safe}}\)、\(\nabla_q h=J_v^\top\hat n\)（`docs/collision_avoidance_cbf.md`）；点云必须先经 MORA 凸分解，OcTree / ESDF 不进快层。
- CBF 行：预测安全行（stride 2，末步必含）+ 衰减行（\(\gamma=0.05\)）+ 二次/线性松弛（\(10^6/10^3\)）；制动裕度扣掉接近速度与延迟行程。`max_slack>1\,\mathrm{mm}\) 或 \(h<0\) 上报，由调用方换目标或停。
- **soft-min 行聚合**：当同一根杆件同时靠近两个障碍时，旧行为是每窗在「谁更近」之间硬切换，命令会抖；打开 `CbfConfig::soft_min_temperature_m = 0.002`（2 mm）后，这两个障碍合并成一条取最危险值的屏障，权重随距离连续换手。对向的障碍从不合并——那是对抗工况，靠停/换目标处理。
- 制动预留默认 50 ms；环境安全距离默认 15 mm，witness hysteresis 默认 0。真机有反馈时仍应以实测 `servo_delay_s` 替换固定延迟。
- 直连 P2P（4 个真实点位、12 组、\(d_{\mathrm{safe}}=5\) mm）：全程无穿透；裸参考穿 36.8 mm 的那条，CBF 守住约 +10 mm。快层只停不绕，换边是上层职责（`docs/regulate.md` §11.1）。

### 动态环境（固定拓扑）

- 场景设备可通过 `SceneLoaderOptions::dynamic_device_ids` 标为动态；设备 URDF 声明的凸块组成一个刚性 `ObjectGroup`，运行中整体平移或旋转。
- 新增合成 box/sphere 注册 API，以及 C++ / Python 动态帧提交接口。单帧最多 4 个预注册障碍，必须完整覆盖注册集合，sequence、时间戳和有限位姿经过校验。
- 单槽单生产者单消费者邮箱只保留最新帧；快层在控制窗首取走最新帧、`SetTransform`、重置 witness hysteresis，再执行 MORA 距离查询、CBF 和 SCM。
- 新增 submitted / accepted / dropped / applied / rejected、最后 sequence 和 frame age 诊断。
- SCM 负责减速、停住和局部安全调节，不做动态全局绕行或换边规划。

### 场景与几何

- `SceneLoader` 读单元 `config.json` → MORA `PlanEnvironment`：静态凸块、排除规则；当前单元 56 个静态凸块，完整查询约 0.7 ms/位形。
- 静态凸块按设备 URDF 声明的 `<convex>` 片段加载（与 planning 一致），不扫 `collision/` 目录、不用 `_cvx` 单壳：C12A 机台目录 32 个片段、URDF 只声明 2 个，另外 30 个包住机座，扫目录时零位穿透才需要默认排除；按声明加载后机台无需排除。
- 法兰工具（4 个）以 `mora::Mountable` 挂在 link6 上——与 universalplanningandcollision 同一机制：工具 URDF 经 `ObjectGroup::CreateFromURDF`（`kMixGroup`，逐 `<convex>` 片段）装载，偏移取 `parameters.tool2flange`，挂载后随臂联动（FK / 碰撞 / 可视化一致），碰撞生效。
- 仓库自带 C12A 单元资产（`assets/machine_2042522135246671872/`：臂 URDF、障碍凸块、4 个法兰工具）。`config/scene.json` 默认 `"assets_root": "../assets"`，相对仓库解析，新检出开箱即用；`config/scene.local.json`（gitignored）与环境变量仍可覆盖。
- `CollisionQuery`：穷举最近对（`early_exit=false`）、见证迟滞、top-K、按组预分配 scratch（每窗不分配）。

### 错误与诊断

- `Result<T>` + `ErrorCode` 全链路；消息必须自足（带值 / 轴号 / 界限），约定见 [technical.md](docs/technical.md) §5.1。
- 新增 `kInfeasible`：几何不可行（目标/起点在碰撞、直线穿障）不再冒充 `kInvalidArgument` / `kSolverFailed`。
- 会话顺序错误统一 `kSessionNotReady`（`CollisionQuery` 未初始化此前误用 `kInvalidArgument`）。
- 场景几何硬失败：声明的片段注册失败直接 `kModelError` 报错，不再静默丢几何；法兰工具 URDF 损坏才跳过，但打 `mora::LogWarn`。
- 场景一致性诊断：设备目录里的凸块数多于 URDF 声明时打 `mora::LogWarn`（C12A 机台 32 对 2 的教训固化进加载器）。
- Python 侧统一抛 `microi_mpc.Error`（`RuntimeError` 子类，带机器可读 `err.code`），旧 `pytest.raises(RuntimeError)` 继续可用。
- `kDefaultC12aExcludedDevice` → `kC12aMachineTableDeviceId`（已非默认排除，改名避免误导）；位置盒判断收敛为 `robot_model::firstOutsideAxis`，runtime / 离线规划 / 直线可行性校验共用同一判定。
- TRACE 诊断补齐：真最小间隙与对标识（`min_clearance_m` / `closest_pair`）、对向标记（`hasOpposingActiveRows` → `opposing_rows`）、停滞标记（`stalled`）、未收敛计数（`unconverged_steps`，`max_consecutive_unconverged > 0` 时连续未收敛升格安全事件停发）。
- 延迟标定：`StateEstimator` 保留 servo 历史，`estimateDelaySamples` 在同一线时间轴上交叉相关，`RealtimeLoopResult::servo_delay_s` 即 command→servo 延迟；标到 `CbfConfig::brake_delay_s` 后制动裕度才定量成立（[collision_avoidance_cbf.md](docs/collision_avoidance_cbf.md) §3）。

### 传输

- `AgilebotRealtimeClient`（默认 TCP :5604 / UDP :5605；`use_rpc` 才拨 NNG :5600）+ `RealtimeLoop`：一包 16×1 ms、ACK 驱动、seq 0 握手、启动保持包、解析 q/v/a/j 校验、失败回滚 + 二类停止、`segment_wall_budget_s` 看门狗、末段 drain。
- 1 ms 填充是 QP 常 jerk 的解析三次式，线上 vel/acc 用解析值（或 MIR 原生值），不用位置后向差分；下一窗初态 = 实际发出的最后一帧（`StateEstimator::setCommandState`）。
- 线编解码为自研 proto2 编解码器，不依赖 libprotobuf 与 Python SDK（`docs/protocol_agilebot_realtime.md`）。

### 离线工具与可视化

- `WorkspacePlanner`：起点→终点关节直线，穿障拒绝，速度按最小间隙收缩。
- `mirPlan` / `mirPlanStates`：MIR `plan(path)` 时间参数化，路点 q/v/a 冻结；用于着陆与离线对照、柜上 1 ms CSV 重放。
- `tests/python/test_regulate_realtime_mock.py`（假柜子）、`example/python/teach_pendant.py`（MORA 示教器记点）、`scene_viz`（OSG 检视）；`dynamic_obstacle_cbf.py` 运行真实 `RealtimeLoop + RecordingTransport` 动态避障，记录实际机械臂命令和障碍位姿，再交给 MORA 离线同步回放（Left/Right 原子切换机器人与完整障碍快照，不提供 Live 流或自动播放）。
- 调参探针 `tools/probe_tune` / `probe_tune_16x16` / `probe_jerk_clip` / `probe_hysteresis` / `probe_softmin_case` / `probe_dynamic_frames`（不进 CMake）。`probe_tune_16x16` 走完整 `RealtimeLoop`、16 个 1 ms 三次式填充 与段末状态写回。
- 调参指南 [tuning.md](docs/tuning.md)：每个旋钮的作用、实测数据、症状对照。

### Python

- pybind11 模块 `microi_mpc`（短名 `import mim`）：配置、离线闭环、`RealtimeLoop` / `AgilebotRealtimeClient` 封装；RT 环、编解码、socket 全部在 C++。
- stub 自动生成（`scripts/generate_stubs_with_docs.py`）；52 个 Python 测试。

### 关键实测

| 项 | 数字 |
| --- | --- |
| park→load 收敛（SPEED 0.4 / 0.8 / 1.0） | 2.59 s / 1.50 s / 1.41 s（MIR 基线 2.64 s） |
| 截断前后空旷短程过冲 | 几十 mrad → ~0.1 mrad |
| ADMM 容差 1e-3→1e-6 的闭环最小间隙 | +9.9 / −19.0 / −150.5 mm → +10.1 / +10.2 / +10.5 mm |
| SPEED=1.0 巡航速度占盒 | 30–40%（可停要求的代价，非权重拖慢） |
| 16×16 默认配方（L=1e3） | 未收敛率 4.1%、峰值 slack 0.425 mm、QP 3.27 / 5.82–6.45 ms |

完整实验依据见 `docs/experiments.md`。

### 已知边界（未实现）

| 项 | 卡点 |
| --- | --- |
| runtime 的 MORA IK 入口（`setCartesianGoal`） | 等 MORA 的 C12A IK 合同（`docs/mora_todo.md` §4.6） |
| 点云在线凸分解 + 命名动态层 + 读者快照 | MORA P0（`docs/mora_todo.md` §4.1–4.3） |
| 换边 / 规划层 | 未做；线程与邮箱合同在 `docs/threads.md` |
| 延迟标定、`DetectCollision` 预分配 | MORA P1（`docs/mora_todo.md` §4.5） |
| 动态对象的形状、凸块拓扑和数量运行中改变 | 只支持固定拓扑的位姿更新；不预测障碍未来运动 |
| 多杆件对向屏障 | soft-min 不合并对向行——靠停/换目标处理 |

实现路线见 `docs/roadmap.md`。

### 依赖

| 依赖 | 关系 |
| --- | --- |
| C++17 / CMake ≥ 3.18 / Eigen3 ≥ 3.4 / OSQP | 必需 |
| MORA（cpp_mora） | 必需（FK / IK、碰撞、场景） |
| microi_ruckig（MIR）≥ 1.2 | 参考轨迹生成（终局着陆、离线时间参数化、对照基准）；不在每窗 QP 路径 |
| OpenSceneGraph | 可选（`MICROI_MPC_BUILD_VIZ`） |
| GTest / pybind11 ≥ 3.0.4 | 测试 / Python |
| JBT C12A（Agilebot GBT） | 默认机型与限幅，实时轨迹协议 |

### 工程

- 单位：库内统一 **rad / m**；命令链起点永远用 command，不用 servo 替换。
- 场景路径：默认仓库内 `assets/machine_<id>/`（`config/scene.json` 的 `"assets_root": "../assets"`）；`config/scene.local.json`（本机，gitignored）与环境变量可覆盖。
- 文档：`docs/README.md`（导航）、`product.md`、`survey.md`（方法调研）、`regulate.md`（算法）、`roadmap.md`（路线）、`experiments.md`（实验依据）、`collision_avoidance_cbf.md`、`perception.md`、`mora_todo.md`、`threads.md`、`technical.md`、`protocol_agilebot_realtime.md`。
- 测试：119 个 C++ GTest（含真实单元场景的碰撞套件与 `computeStep` 模糊测试）+ 52 个 Python 测试。
