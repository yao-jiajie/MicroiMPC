# MicroiMPC 软件工程规范、C++17 API 与构建部署手册

## 摘要

本文档系统定义 **MicroiMPC** 软件工程架构规范、核心 C++17 命名空间与公开接口、跨语言 Python（pybind11）绑定机制、系统依赖拓扑以及自动化测试套件。

遵循现代工业控制软件工程原则（严格对齐 MISRA C++ 与 ISO C++17 内存安全规范），实时控制主路径严格实现**零动态内存申请（Zero-Allocation）**、强类型状态机隔离与基于 RAII 的资源生命周期管理。

---

## 1. 软件构件与命名空间拓扑

- **发行版本号**：`MICROI_MPC_VERSION` 与 CMake、`pyproject.toml` 统一对齐为 **0.4.0**；
- **C++ 核心命名空间**：`microi_mpc`；
- **顶层调度类**：`microi_mpc::MicroiMPC`（主入口，管理状态机、估计器、规划与安全调度）；
- **公用总头文件**：`#include <microi_mpc/microi_mpc.h>`；
- **Python 模块导入规范**：`import microi_mpc as mim`。

---

## 2. 依赖拓扑矩阵与 CMake 编译选项

| 依赖库名称 | 版本基线 | 链接模式 | 引入必要性与功能职责 |
| :--- | :--- | :--- | :--- |
| **C++ 编译标准** | $\ge \mathrm{C++17}$ | 原生编译 | 结构化绑定、`std::optional`、`std::string_view` 等强类型支持。 |
| **Eigen3** | $\ge 3.4.0$ | 静态头文件 | 线性代数矩阵运算；强制定义 `EIGEN_MPL2_ONLY`，确保商业开源合规。 |
| **OSQP** | $\ge 0.6.2$ | 静态/动态库（系统 / vcpkg） | 热启动 ADMM 备选后端（`QpBackend::kOsqp`）；`find_package(osqp)`，沿用系统安装。 |
| **PIQP** | `v0.6.4` | 静态库（thirdparty，header-only + 模板实例化） | `QpBackend::kPiqp`：原生双边行约束（无锥行翻倍）的近端内点法；12d 实测 mean 11.0 / p99 14.8 ms，6d 每 QP 4.2 ms。 |
| **Clarabel** | `v0.11.1` | Rust 静态库（thirdparty） | 默认高精度内点法后端（`QpBackend::kClarabel`，`solver_eps_abs = 1e-6`）；`thirdparty/Clarabel.cpp` 含 Clarabel.rs 与 `cargo vendor`，需要 rustc $\ge 1.70$。 |
| **MORA (cpp_mora)**| 最新主线 | 动态链接 | 正向/逆向运动学（FK/IK）、雅可比计算、FCL 凸多面体碰撞检测引擎。 |
| **MicroiRuckig (MIR)**| $\ge 1.3.0$ | 静态/动态库 | 终点最优停稳参数化、离线时序生成；**严禁侵入 16 ms 实时优化主热路径**。 |
| **OpenSceneGraph** | $\ge 3.6$ | 可选链接 | 离线场景与机器人状态可视化回放（`MICROI_MPC_BUILD_VIZ`）。 |
| **nng (nanomsg-next-gen)**| $\ge 1.8.0$ | 静态链接 | 底层 Agilebot 硬件控制柜 RPC 辅助通信协议栈（WebSocket）。 |

### 2.1 构建命令全集

```bash
# 1. 标准 C++ 静态库与测试套件构建
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMICROI_MPC_BUILD_TESTS=ON
cmake --build build -j$(nproc)

# 2. 自动化回归测试执行
ctest --test-dir build --output-on-failure

# 3. Python 扩展模块就地安装 (PEP 517 / PEP 660)
python3 -m pip install -e . --no-build-isolation

# Clarabel（thirdparty）需要 rustc >= 1.70；可用 -DMICROI_MPC_CLARABEL_DIR 指向外部树
```

---

## 3. 核心 C++17 公开 API 与状态机交互规范

### 3.1 顶层 `MicroiMPC` 核心生命周期接口

```cpp
namespace microi_mpc {

class MicroiMPC {
public:
    MicroiMPC();
    ~MicroiMPC();

    // 1. 初始化与参数配置 (支持动态配置热重载)
    Result<void> configure(const MicroiMPCConfig& config);

    // 2. 场景装载与几何环境关联 (调用 MORA 凸体模型)
    Result<void> loadScene(const std::string& scene_dir, const SceneLoaderOptions& opt = {});

    // 3. 状态复位与初始构型绑定 (由已发指令状态驱动)
    void reset(const JointPosition& initial_command_rad);

    // 4. 参考目标设定
    Result<void> setGoal(const JointPosition& goal_rad); // SGR 目标
    reference::ReferenceRejectReason submitTrackReference(reference::NominalWindow window); // Track 动态参考

    // 5. 核心单步推进流水线 (16 ms 周期内调用一次)
    Result<ControlStepResult> computeStep();

    // 6. 状态观测与几何审计接口
    [[nodiscard]] const estimation::StateEstimator& estimator() const noexcept;
    [[nodiscard]] Result<BarrierClearance> barrierClearanceAt(const JointPosition& command_rad);
};

} // namespace microi_mpc
```

---

## 4. 强类型异常与错误码体系（`Result<T>` 范式）

代码库在核心实时路径**完全禁用 C++ 运行时异常（`throw` / `try-catch`）**，统一采用强类型函数式单值返回容器 `Result<T>`：

```cpp
template <typename T>
class Result {
public:
    bool ok() const noexcept;
    ErrorCode code() const noexcept;
    const std::string& message() const noexcept;
    const T& value() const; // 若 !ok() 则触发断言防御
};
```

| 核心错误码 (`ErrorCode`) | 触发代数与物理语义 | 系统规定恢复行为 |
| :--- | :--- | :--- |
| `kInvalidArgument` | 构型包含 NaN、越界或矩阵维度不匹配。 | 拦截并丢弃当前帧，维持上一合法指令。 |
| `kSolverFailed` | OSQP 达到最大迭代上限仍发散，或约束矩阵奇异。 | 上报失败并交由调用方处理（无隐藏回退）。 |
| `kCollisionDetected` | 构型进入死锁对向区且松弛量超出硬停门限。 | 立即停发新指令，触发控制柜二类停止并上报调度。 |
| `kSessionNotReady` | 未调用 `loadScene` 即开启安全约束运算。 | 阻断执行并提示初始化顺序违规。 |

# 或：--shape box；--no-viz 只跑控制和导出
# 默认四障碍；单障碍归因模式：--obstacles 1
```

### CI（GitLab）

当前 CI 只产出两类 x86_64 Linux 产物：一个 Ubuntu 24.04 `.deb`，以及 CPython 3.10–3.14 的 `manylinux_2_34` wheels。见 [`.gitlab-ci.yml`](../.gitlab-ci.yml)。不发布产物，也不构建 Windows 包。

- Job 带 `docker` + `linux` tag，跑在 algo-smoke Linux Docker runner 上（组共享 runner 几乎全是 Windows 或专用机，不写 tag 会一直 pending）。

- DEB job 使用 MIR（MicroiRuckig，参考轨迹生成库）同款 Ubuntu 24.04 镜像；wheel matrix 使用 cpp_mora 已审计的 `manylinux_2_34_x86_64` 镜像。job 启动时通过 GitLab Tags API 解析 MORA 最新稳定语义版本 tag，再下载该 tag 流水线的 `build:linux:wheel-sdk` 与 `deps:linux:wheel` artifacts。

- `ci/setup-internal-deps.sh` 同样通过 Tags API 解析 microi_ruckig 最新稳定 tag 并从源码构建；已有 `MORA_SDK_ROOT` 时直接使用解包的 manylinux SDK，不再安装 MORA DEB。wheel 由 `auditwheel repair --plat manylinux_2_34_x86_64` 修复原生依赖闭包，安装后按 ABI（二进制接口）运行 Python 测试。

- 内部依赖 URL 用 CI 变量覆盖：`MORA_DEB_URL` / `MIR_DEB_URL`（或 `MORA_VERSION` / `MIR_VERSION`）；项目号已默认 `MORA_PROJECT_ID=385`、`MIR_PROJECT_ID=151`。MORA 跨项目 registry 读不到时设 `DEP_REGISTRY_TOKEN`。

- 官方 MORA deb 关 OSG，CI 里 `MICROI_MPC_BUILD_VIZ=OFF`。

```bash
# 本地复现 cpp_tests（本机已有 MORA / microi_ruckig / OSQP）：
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMICROI_MPC_BUILD_PYTHON_MODULE=OFF -DMICROI_MPC_BUILD_VIZ=OFF
```

---

## 2. 仓库布局

```text
include/microi_mpc/   公共头
src/                     实现 + bindings.cpp
tests/                   C++ GTest + tests/python
example/                 离线 / 实机示例
docs/                    README.md 是阅读地图；product.md 是产品定义
proto/agilebot/          JBT 实时轨迹 protobuf
assets/                  C12A 单元资产（臂 URDF、障碍凸块、4 个法兰工具）
config/                  scene.json + scene.local.json.example
```

场景解析链：`config/scene.json` 默认 `"assets_root": "../assets"`（相对仓库解析，开箱即用）→ `config/scene.local.json`（本机覆盖，gitignored）→ `loadScene()` 的显式参数。

总头文件：`#include <microi_mpc/microi_mpc.h>`。

日志：`microi_mpc/logger.h`（MIR logger 的同款移植：线程安全单例、按 level 过滤输出、控制台 + 按日文件、重复日志合并；`MIM_LOG_*` 宏）。配置全走 API（`setLevel` / `setLogDirectory` 等），不读环境变量；只用于 configure / load / 错误报告等非实时路径，1 ms / 16 ms 实时路径保持静默（每窗遥测走 `SegmentDiagnostics`）。

---

## 3. 常量

`JointPosition` = `std::array<double, kMaxAxes>`（12 格存储上界），前 `JointLimit::dof` 格为活动轴，单位 rad。

| 常量 | 值 |
| --- | --- |
| `kDefaultControlPeriodSeconds` | 0.004（离线 / 单点路径；**不是** GBT（Agilebot）线周期） |
| `kAgilebotSamplePeriodSeconds` | 0.001 |
| `kAgilebotSegmentPeriodSeconds` | 0.016（16 × 1 ms，即 16 个 1 ms 采样点） |
| `kDefaultMpcHorizon` | 16 |
| `kMaxAxes`（存储容量） / `kC12aAxes` / `kAgilebotAxes` | 12 / 6 / 6 |

---

## 4. `MicroiMPC`

| 方法 | 说明 |
| --- | --- |
| `loadRobotModel(urdf)` / `loadDualArmModel(urdf_a, urdf_b)` | 加载 MORA URDF；dual 版本组合成单个 12 轴模型（命令轴 0-5 左臂、6-11 右臂） |
| `configure(config)` | 建 MPC（模型预测控制）/ Safety / Estimator；CBF 行容量在此固定；`config.reference_strategy` 是唯一运行时策略入口，单向派生 QP 的 `mpc.reference_mode`、内部 MIR 工作线程与外部窗口 mailbox |
| `loadScene(dir, options)` | 装载场景（开 CBF 时必做）；`controlled_arm_index` 选择本实例驱动的臂，其余臂作为碰撞几何；`drive_all_arms=true` 时本实例同时驱动全部臂，CBF 行给出各臂梯度块 |
| `reset(q0_rad)` | 重置 command 历史；清 PSF 参考状态 |
| `setGoal(q_rad)` | 关节目标；超出关节限幅就拒绝；Regulate 策略下等价于 `updateTarget(q)`，ExternalWindow 下保留旧的同步设定点语义 |
| `updateTarget(q, v, a)` | 最新关节目标；Regulate 用位置，MIR 用完整状态；参考生成在 C++ 内部 |
| `prepareStep(wait)` / `commitStep(step)` | 准备但不提交 / 发送成功后提交同一解析状态 |
| `submitTrackReference(window)` | 慢线程提交一窗移动参考轨迹；返回拒绝原因（0 = 接受），只保留最新一帧 |
| `trackReferenceDiagnostics()` | 参考窗口缓存（单生产者、单消费者、只保留最新一帧）计数 |
| `referencePolicy()` | 参考策略 `ReferencePolicy::{Regulate, PSF}` |
| `runtimeStatus()` | 上一提交窗诊断（age / deviation / slack / sequence） |
| `barrierClearanceAt(q_rad)` / `setExternalRobotJoints(arm_index, q_rad)` | 最近接触对 `(h, 真实距离, pair)` / 每窗刷新多臂场景里其他臂的关节位形 |
| `pushServoObservation(q_rad)` | 可选反馈 |
| `computeStep()` | 取走缓存中的最新帧 → 查询 → MPC → 校验解析末端 → pushCommand（无状态预测安全滤波；不做单分量截断） |

没有 `setCartesianGoal`。笛卡尔先 MORA 逆解再 `setGoal`。没有 `setGoal` 且没有 PSF 参考时 `computeStep()` 返回 `kSessionNotReady`；PSF 配置下未收到参考（或参考过期）时按当前 command 保持。`max_slack` 升高时，由调用方更换目标或停止。

```cpp
microi_mpc::MicroiMPC stream;
microi_mpc::MicroiMPCConfig cfg;
cfg.mpc.horizon = 16;
cfg.sgr.enabled = true;  // 默认开；false 时直接瞄准 setGoal()
stream.configure(cfg);
stream.loadScene(scene_dir, options);
stream.reset(q_start);
if (auto ok = stream.setGoal(q_goal); !ok) { /* 超出限幅 */ }
auto step = stream.computeStep();
auto& r = step.value;  // r.reference_policy / r.active_cbf
                       // r.max_slack / r.nominal_error_rad / r.reference_age_s
```

目标驱动 PSF 使用 `reference_strategy = reference::ReferenceStrategy::kMir`
和 `updateTarget()`，详见 [target_tracking.md](target_tracking.md)。
低层外部窗口接口（默认关）：

```cpp
cfg.reference_strategy = microi_mpc::reference::ReferenceStrategy::kExternalWindow;
cfg.track.stale_after_s = 0.0;        // 默认 0：参考走完前一直有效
                                      // >0 才监视必须逐窗刷新的生产者
stream.configure(cfg);

reference::MirNominalSource source(model.jointLimit(), {.dt = cfg.control_period});
// 慢线程：从最后已发 command 状态生成一窗，再 submitTrackReference()
auto window = source.planToGoal(stream.estimator().commandPosition(),
                                stream.estimator().commandVelocity(),
                                stream.estimator().commandAcceleration(),
                                goal, sequence++);
stream.submitTrackReference(std::move(window.value));
```

---

## 5. Python

模块名 `microi_mpc`，日常 `import microi_mpc as mim`。

已导出：配置与 runtime、`mir_plan` / `mir_plan_states` / `mir_plan_csv`（起始/终端状态 `start_velocity` / `start_acceleration` / `goal_velocity` / `goal_acceleration` 均可选；多点路径可用 `optimize_intermediate_states=True` 固定路点位置并优化中间点通过速度/加速度）、线编解码、`WorkspacePlanner`、`AgilebotRealtimeClient` / `RecordingTransport` / `RealtimeLoop`、场景 `load_site_config` / `resolve_scene_dir` / `inspect_scene`；目标闭环：`ReferenceStrategy` / `MirTrackingMode` / `MirTrackingConfig`、`MicroiMPC.update_target` / `prepare_step` / `commit_step`；低层窗口：`ReferenceMode` / `ReferenceRejectReason`、`TrackConfig`、`NominalState` / `NominalWindow`、`MirNominalSource`、`MicroiMPC.submit_track_reference` / `track_reference_diagnostics`；0.4.0：`MirRealtimeSource` / `MirRealtimeSourceConfig`、`QpBackend`（可选 Clarabel）；诊断：`ReferencePolicy` / `RuntimeStatus`、`MicroiMPC.reference_policy` / `runtime_status`；多臂场景：`load_scene(..., controlled_arm_index)`、`set_external_robot_joints`、`barrier_clearance_at` / `BarrierClearance`、`SceneInfo.arm_device_ids` / `controlled_arm_index`。

实时环、编解码、套接字都在 C++。存根：`scripts/generate_stubs_with_docs.py`。

### 5.1 错误约定

C++ 侧一切可失败操作走 `Result<T>`：`ErrorCode` + 消息（`include/microi_mpc/error.h`）。Python 侧同一错误抛 `microi_mpc.Error`（`RuntimeError` 子类）：`str(err)` 是 `"CodeName: message"`，`err.code` 是机器可读码，`error_code_to_string(code)` 换回名字。

约定：

- 消息必须自足：带值、带轴号、带界限。例：`Regulate goal is outside the position box: joint 3 value 3.5 rad outside [-2.5, 2.5]`。

- 会话顺序错误（configure / loadScene / setGoal 没先调）用 `kSessionNotReady`。

- 几何上不可行（目标/起点在碰撞里、直线穿障）用 `kInfeasible`，不是 `kInvalidArgument` 或 `kSolverFailed`。

- 场景几何不完整是硬错误：声明的片段注册失败直接报 `kModelError`；法兰工具 URDF 坏了才允许跳过，但必须调用 `mora::LogWarn`，不允许静默丢弃几何。

---

## 6. 测试与示例

| 目标 | 覆盖 |
| --- | --- |
| `StateEstimatorTest` | 差分、`setCommandState` |
| `MirP2p` | 差分可行性、原生 PVA |
| `SafetyLimiterTest` | 四盒（位置、速度、加速度、jerk 的限幅范围，即盒子约束）求交 |
| `MPCSolverTest` / `CbfMpcTest` | QP 与安全约束行 |
| `RegulateSetpointTest` | 可停车区间与目标投影 |
| `NominalReferenceTest` | 参考校验与序号/时间推进 |
| `TrackModeTest` / `MicroiMpcTrackTest` | `ReferenceMode::kPSF`、运行时参考策略与无状态安全滤波 |
| `RrtPlannerTest` / `RrtRegulateWalkTest` | 离线 RRT（快速扩展随机树）链与逐个路点执行 |
| `DualArmSceneTest` | 双臂场景装载（controlled arm、`SetBaseTransform`）、external joints 驱动臂间 CBF、共享区 runtime 互斥 |
| `DualArm12DTest` | 12 轴统一系统：几何与两实例一致、臂-臂 CBF 行含双臂 Jacobian 块、交叉 P2P（点到点）无 CBF 时深度穿透、有 CBF 时到达 |
| `DynamicObstaclesTest` | 固定形状障碍的位姿缓存 |
| `RealtimeLoopTest` | 模拟总线：1 点与 16 点、回滚、取帧 |
| `AgilebotCodecTest` | 线帧与 ACK |
| `microi_mpc_regulate_realtime` | 实机 / `--dry-run` |
| `example/python/regulate_realtime.py` | 同一条 C++ 实时环的 Python 封装 |
| `example/python/track_realtime.py` | PSF 演示：每窗 `MirRealtimeSource` 从当前 command 状态生成名义参考（`--mode direct|optimize-fast|optimize`）→ 最新窗缓存 → MPC-CBF 作为预测安全滤波器跟踪，每窗 backup 验证与回退 |
| `example/python/dual_arm.py` | 双臂 P2P（交叉点对）：`--mode direct`（12 维直连基线，中途深度穿透 −32 mm）|`6d`（两实例 Track + 事件重规划，到达 +28.7 mm）|`12d`（统一 12 轴 QP，到达 +45.4 mm）；`--reference regulate|direct|optimize-fast|optimize`（6d 与 12d）、`--bench`、`--no-cbf`、回放默认开（`--no-viz` 关闭）（`dual_arm_common.py` 为共享实现；`SPEED_SCALE` 缩放 URDF v/a/j，MIR `speed_scale=1`） |
| `example/python/rrt_track_pipeline.py` | 离线 RRT 链 → MIR 逐点参考 + settle（停稳条件）切换（`SETTLE_RAD` / `SETTLE_VEL`（速度差）/ `SETTLE_PACKETS` / `SETTLE_MAX_STEPS` 可配）→ Track 执行；CBF 事件时重定时当前点 |

---

## 7. 实机

1. `AgilebotRealtimeClient`：默认 TCP :5604 / UDP :5605。实机上 16 × 1 ms、16 ms QP 窗、恒定 jerk 填充。

2. 参考与命令均为 rad；线上按协议换算。不要用运动中的 servo 作为第一包。

3. 起点：`--start` / `START`。

4. 下一窗口的初始状态 = 实际发出的最后一帧。失败回滚、二类停止。

5. 校验：逐个 1 ms frame 检查解析 q/v/a/j 关节限幅范围。碰撞只在 QP 预测点（QP 时域上的离散时刻，每个预测点间隔一个控制窗）检查。看 `SegmentDiagnostics::work_ms`。

6. 四步验收（`--hold` → `--replay-deg` → `--delta-deg` → `--cbf`）的完整说明见 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) §6。
