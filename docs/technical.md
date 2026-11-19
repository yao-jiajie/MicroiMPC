# MicroiMPC 软件工程规范、C++17 API 与构建部署手册

## 摘要

本文档系统定义 **MicroiMPC** 软件工程架构规范、核心 C++17 命名空间与公开接口、跨语言 Python（pybind11）绑定机制、系统依赖拓扑以及自动化测试套件。

实时控制主路径以预分配为目标（QP 工作区在 `configure` 时固定；MORA 碰撞查询仍有分配，见 §11），错误走 `Result<T>`，资源用 RAII 管理。

章节：§1 构件；§2 依赖与构建；§3 核心 API；§4 错误码；§5 CI；§6 仓库布局；§7 常量；§8 `MicroiMPC` 方法与候选解验收；§9 Python；§10 测试与示例；§11 实机。

---

## 1. 软件构件与命名空间拓扑

- **发行版本号**：`MICROI_MPC_VERSION` 与 CMake、`pyproject.toml` 统一对齐为 **0.5.0**；
- **C++ 核心命名空间**：`microi_mpc`；
- **顶层调度类**：`microi_mpc::MicroiMPC`（主入口，管理估计器、参考生成、MPC 与 CBF；运行时无执行状态机）；
- **公用总头文件**：`#include <microi_mpc/microi_mpc.h>`；
- **Python 模块导入规范**：`import microi_mpc as mim`。

---

## 2. 依赖拓扑矩阵与 CMake 编译选项

| 依赖库名称 | 版本基线 | 链接模式 | 引入必要性与功能职责 |
| :--- | :--- | :--- | :--- |
| **C++ 编译标准** | $\ge \mathrm{C++17}$ | 原生编译 | 结构化绑定、`std::optional`、`std::string_view` 等强类型支持。 |
| **Eigen3** | $\ge 3.4.0$ | 静态头文件 | 线性代数矩阵运算；强制定义 `EIGEN_MPL2_ONLY`，确保商业开源合规。 |
| **OSQP** | $\ge 0.6.2$ | 静态/动态库（系统 / vcpkg） | 热启动 ADMM 备选后端（`QpBackend::kOsqp`）；`find_package(osqp)`，沿用系统安装。 |
| **PIQP** | `v0.6.4` | 静态库（thirdparty，header-only + 模板实例化） | 默认后端（`QpBackend::kPiqp`）：原生双边行约束（无锥行翻倍）的近端内点法；12d 实测 mean 11.0 / p99 14.8 ms，6d 每 QP 4.2 ms。 |
| **Clarabel** | `v0.11.1` | Rust 静态库（thirdparty） | 高精度内点法备选（`QpBackend::kClarabel`，`solver_eps_abs = 1e-6`）；`thirdparty/Clarabel.cpp` 含 Clarabel.rs 与 `cargo vendor`，需要 rustc $\ge 1.70$。 |
| **HPIPM / BLASFEO** | 见 [预测几何文档](prediction_geometry.md#7-使用与构建)的提交版本 | 外部安装前缀 | 原生阶段式硬约束 OCP-QP；`MICROI_MPC_HPIPM_ROOT` 指定前缀，CMake 导出包同样查找此依赖。 |
| **MORA (cpp_mora)**| $\ge 1.6$ | 动态链接 | 正向/逆向运动学（FK/IK）、雅可比计算、FCL 凸多面体碰撞检测引擎。`find_package(MORA 1.6)`。 |
| **MicroiRuckig (MIR)**| $\ge 1.3.0$ | 静态/动态库 | 每周期在 QP 前同步生成目标参考，计入 16 ms 工作预算；另支持离线时序生成。 |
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

## 3. 核心 C++17 公开 API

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
    Result<void> setGoal(const JointPosition& goal_rad);            // 关节目标
    Result<void> updateTarget(const JointPosition& q,
                              const JointPosition& v = {},
                              const JointPosition& a = {});         // 最新目标（线程安全）
    reference::ReferenceRejectReason submitTrackReference(reference::NominalWindow window); // 低层外部窗口

    // 5. 单步推进 (16 ms 周期内调用一次)
    Result<ControlStepResult> prepareStep(bool wait_for_reference = true); // 不提交
    Result<void> commitStep(const ControlStepResult& step);                 // 发送成功后提交
    Result<ControlStepResult> computeStep();                                // 离线：准备并立即提交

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
struct Result {
    ErrorCode code = ErrorCode::kOk;
    T value{};
    std::string message;

    [[nodiscard]] bool ok() const noexcept;
    explicit operator bool() const noexcept;
    static Result success(T v);
    static Result failure(ErrorCode c, std::string msg = {});
};
// Result<void> 同形，无 value 字段
```

| 核心错误码 (`ErrorCode`) | 触发代数与物理语义 | 系统规定恢复行为 |
| :--- | :--- | :--- |
| `kInvalidArgument` | 构型包含 NaN、越界或矩阵维度不匹配。 | 拦截并丢弃当前帧，维持上一合法指令。 |
| `kSolverFailed` | QP 后端报告不可行、数值失败或未返回候选。 | 上报失败并交由调用方处理（无隐藏回退）。 |
| `kLimitViolation` | 候选解的解析 q/v/a/j 超出物理限幅（见 §8.1）。 | 整窗拒绝，不提交，不做单分量截断。 |
| `kInfeasible` | 几何上不可行：目标 / 起点在碰撞里、直线穿障。 | 上报，由调用方换目标或交给慢层。 |
| `kSessionNotReady` | 会话顺序错误，例如未 `configure` / `loadScene` / `setGoal` 就调用。 | 阻断执行并提示初始化顺序违规。 |
| `kModelError` | 模型或场景几何不完整（声明的片段注册失败等）。 | 硬错误，不静默丢弃几何。 |
| `kNotConnected` / `kTimeout` / `kCommunicationError` / `kProtocolError` | 实时传输层错误。 | 回滚窗口状态并发送二类停止。 |

完整枚举见 `include/microi_mpc/error.h`；松弛量超限不是错误码，而是 `ControlStepResult::max_slack` 诊断，由调用方决定停止或改目标。

## 5. CI（GitLab）

当前 CI 只产出两类 x86_64 Linux 产物：一个 Ubuntu 24.04 `.deb`，以及 CPython 3.10–3.14 的 `manylinux_2_34` wheels。见 [`.gitlab-ci.yml`](../.gitlab-ci.yml)。不发布产物，也不构建 Windows 包。

- Job 带 `docker` + `linux` tag，跑在 algo-smoke Linux Docker runner 上（组共享 runner 几乎全是 Windows 或专用机，不写 tag 会一直 pending）。

- DEB job 使用 MIR（MicroiRuckig，参考轨迹生成库）同款 Ubuntu 24.04 镜像；wheel matrix 使用 cpp_mora 已审计的 `manylinux_2_34_x86_64` 镜像。job 启动时通过 GitLab Tags API 解析 MORA 最新稳定语义版本 tag，再下载该 tag 流水线的 `build:linux:wheel-sdk` 与 `deps:linux:wheel` artifacts。

- `ci/setup-internal-deps.sh` 同样通过 Tags API 解析 microi_ruckig 最新稳定 tag 并从源码构建；已有 `MORA_SDK_ROOT` 时直接使用解包的 manylinux SDK，不再安装 MORA DEB。wheel 由 `auditwheel repair --plat manylinux_2_34_x86_64` 修复原生依赖闭包，安装后按 ABI（二进制接口）运行 Python 测试。

- 实时跟踪要求 MIR ≥ 1.4 的秒制接口（`look_ahead_time` / `adaptive_horizon`）。本地源码版可先安装到独立 prefix，然后通过 `-Dmicroi_ruckig_DIR=<prefix>/lib/cmake/microi_ruckig` 选择。运行测试时也要让该 prefix 的 `lib` 优先进入 `LD_LIBRARY_PATH`，避免 MORA 的加载路径引入同名旧 MIR；wheel 的运行库打包与 stub 生成使用同一个导入目标。

- 内部依赖 URL 用 CI 变量覆盖：`MORA_DEB_URL` / `MIR_DEB_URL`（或 `MORA_VERSION` / `MIR_VERSION`）；项目号已默认 `MORA_PROJECT_ID=385`、`MIR_PROJECT_ID=151`。MORA 跨项目 registry 读不到时设 `DEP_REGISTRY_TOKEN`。

- 官方 MORA deb 关 OSG，CI 里 `MICROI_MPC_BUILD_VIZ=OFF`。

```bash
# 本地复现 cpp_tests（本机已有 MORA / microi_ruckig / OSQP）：
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMICROI_MPC_BUILD_PYTHON_MODULE=OFF -DMICROI_MPC_BUILD_VIZ=OFF
```

---

## 6. 仓库布局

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

## 7. 常量

`JointPosition` = `std::array<double, kMaxAxes>`（12 格存储上界），前 `JointLimit::dof` 格为活动轴，单位 rad。

| 常量 | 值 |
| --- | --- |
| `kDefaultControlPeriodSeconds` | 0.004（离线 / 单点路径；**不是** GBT（Agilebot）线周期） |
| `kAgilebotSamplePeriodSeconds` | 0.001 |
| `kAgilebotSegmentPeriodSeconds` | 0.016（16 × 1 ms，即 16 个 1 ms 采样点） |
| `kDefaultMpcHorizon` | 16 |
| `kMaxAxes`（存储容量） / `kC12aAxes` / `kAgilebotAxes` | 12 / 6 / 6 |

---

## 8. `MicroiMPC`

| 方法 | 说明 |
| --- | --- |
| `loadRobotModel(urdf)` / `loadDualArmModel(urdf_a, urdf_b)` | 加载 MORA URDF 并导入实际模型的 q/v/a/j 限幅；dual 版本分别读取两臂并拼接。显式且轴数匹配的 `model().setJointLimit(...)` 覆盖保留。应在 `configure` 前加载模型并设置限幅 |
| `configure(config)` | 建 MPC / Safety / Estimator，固定 CBF 行容量；`reference_strategy` 派生 QP 模式，内置 MIR 在控制线程同步生成，只有外部窗口使用 mailbox |
| `loadScene(dir, options)` | 装载场景（开 CBF 时必做）；`controlled_arm_index` 选择本实例驱动的臂，其余臂作为碰撞几何；`drive_all_arms=true` 时本实例同时驱动全部臂，CBF 行给出各臂梯度块 |
| `reset(q0_rad)` | 重置 command 历史；清 PSF 参考状态 |
| `setGoal(q_rad)` | 关节目标；超出关节限幅就拒绝；Regulate / MIR 策略下等价于 `updateTarget(q)`；ExternalWindow 只接受 `submitTrackReference(window)`，点目标不会驱动外部窗口的结束判据 |
| `updateTarget(q, v, a)` | 最新关节目标；Regulate 用位置，MIR 用完整状态；参考生成在 C++ 内部 |
| `prepareStep(wait)` / `commitStep(step)` | 准备但不提交 / 发送成功后提交同一解析状态 |
| `submitTrackReference(window)` | 慢线程提交一窗移动参考轨迹；返回拒绝原因（0 = 接受），只保留最新一帧 |
| `trackReferenceDiagnostics()` | 参考窗口缓存（单生产者、单消费者、只保留最新一帧）计数 |
| `referencePolicy()` | 参考策略 `ReferencePolicy::{Regulate, PSF}` |
| `runtimeStatus()` | 上一提交窗诊断（age / deviation / slack / sequence） |
| `barrierClearanceAt(q_rad)` / `setExternalRobotJoints(arm_index, q_rad, velocity_rad_s)` | 最近接触对 `(h, 真实距离, pair)` / 每窗刷新多臂场景里其他臂的关节位形和解析速度 |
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
和 `updateTarget()`，详见 [psf.md](psf.md)。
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

### 8.1 候选解验收

QP 返回候选向量不等于允许提交。`MPCSolver` 与发送侧对候选做独立的物理检查，任何一项不过都整窗拒绝，command 状态不提交。

**已实现的契约**

- 后端状态：OSQP 的 SOLVED、SOLVED_INACCURATE、MAX_ITER_REACHED 返回候选，其他状态拒绝；Clarabel 只接受 Solved / AlmostSolved；PIQP 的 MAX_ITER 同样返回候选。映射见 [qp_solver_backends.md](qp_solver_backends.md) §7.5；
- 软 CBF 不会让数学 QP 变得不可行：只要硬 q/v/a/j 约束本身有可行解，每条激活的安全 / 衰减行都有一个非负、无上界的松弛，增大松弛总能满足有限的 CBF 下界。这里的「可行」不代表松弛小，也不代表几何安全；硬运动学行本身不可行时，松弛修不了；
- 最坏行：分别计算原始向量与 jerk 裁剪后向量的最坏行，按 $\max(l-Ax,\ Ax-u,\ 0)$ 恢复成各自的 SI 单位（rad、rad/s、rad/s²、rad/s³ 或 m），按「违约量 / 允许量」挑最坏，不跨量纲直接比较绝对值；
- 裕度不是物理盒外的允许量：q/v/a 内缩行可以消耗已装配的裕度，随后独立检查所有预测常 jerk 段的物理限值；
- 物理 q/v/a/j 比较容差为 `1e-9 + 1e-9 * max(abs(lo), abs(hi))`，各量用自身 SI 单位，独立于求解器 eps；离线提交与发送采样共用同一个检查器；
- 常 jerk 段检查起点、终点、$a(t)=0$ 的速度极值点与 $v(t)=0$ 的位置极值点；不修改 q/v/a，也不代表连续碰撞或持续可行性证明；
- CBF / 松弛行用 10 μm 的物理行精度。软行检查**包含返回松弛**的不等式；jerk 盒裁剪后，软松弛会被增大到执行 jerk 对应的最小非负修复值，不改变执行的 q/v/a，也不要求松弛为零。硬 CBF 在验收前把松弛置零。

**诊断接口**

`MicroiMPC::captureFirstRejectedQp(true)` 在 `configure` 后调用（也可直接用于 `mpc::MPCSolver`）；`firstRejectedQp()` 返回第一次验收失败的只读快照，生命周期到关闭 / 重新启用捕获或对象销毁为止，不得与 compute 并发使用。快照包含 P/A/q/l/u、原始与输出解、行物理缩放、初始 q/v/a、jerk / 松弛 / 屏障缩放、MPC 配置、物理限值、求解状态与残差、拒绝原因。关闭时不复制矩阵；开启后在首次拒绝时分配内存，不适合产品实时运行。快照不含后端内部的 warm start 与自适应 ρ 历史，可用于同一数学 QP 的冷启动比较，不能声称精确复现原 ADMM 迭代；后端在返回候选前直接报不可行时不捕获快照。

**已有测量**

- 合成的深度违反屏障用例有冻结矩阵的冷启动重放回归：原候选加速度行违约超过 1 rad/s²；20000 次迭代、eps = 1e-9、开 polish 的离线重放可把逐行物理残差压到各自 SI 单位的 1e-5 以内。这只说明该合成 QP 能达到这个精度；
- 双臂 6D 受控运行（80 包）：默认 200 次迭代在第二个预测结点报告 axis 3 加速度硬行违约约 1.64e-3 rad/s²；eps 调到 1e-6 后仍使用 200 次迭代，第 16 个结点的速度硬行违约约 6.51e-3 rad/s；临时使用 5000 次、eps = 1e-6 能够完成运行，但最终误差约 0.0108 rad、最大软松弛约 70.48 mm，仍未收敛到目标。增加迭代次数只说明该问题需要更多数值计算，不能作为实时路径修复；默认预算拒绝的是未通过物理验收的有限迭代候选，并不等同于证明 QP 不可行；
- jerk 裁剪后的软松弛修复已验证：只增大对应松弛，不改变实际 jerk/q/v/a，解决了裁剪造成的 CBF 行假拒绝；硬运动学行仍不能由松弛掩盖。

**未完成**

严格验收会拒绝过去默认成功的截断 CBF 候选。需要冻结同一个 QP，检查行缩放、装配、硬运动学可行性、warm / cold start 与后端交叉验证；不能把不同闭环调参结果当作同一个 QP 的因果结论。当前没有把截断迭代宣称为 QP 不可行，也没有加入自动加迭代、jerk 修复或回退。加速度行的 $10\times\max(\varepsilon_{\mathrm{abs}},\varepsilon_{\mathrm{rel}})\times j_{\max}T$ 内缩是工程启发式，不是后端终止准则在物理单位下的严格误差上界。大松弛时的停止 / 改目标策略仍需明确，当前没有隐式阈值或自动恢复。

---

## 9. Python

模块名 `microi_mpc`，日常 `import microi_mpc as mim`。

已导出：配置与 runtime、`mir_plan` / `mir_plan_states` / `mir_plan_csv`、线编解码、
`WorkspacePlanner`、`AgilebotRealtimeClient` / `RecordingTransport` / `RealtimeLoop`、场景加载与检查。
目标闭环入口是 `MicroiMPC.update_target` / `compute_step`；`prepareStep` / `commitStep`
为 C++ 接口，Python 不导出。外部窗口使用 `NominalWindow`、`MirNominalSource`、
`submit_track_reference` / `track_reference_diagnostics`。`MirRealtimeSourceConfig.horizon`
指定预测步数，`QpBackend` 可选 OSQP / Clarabel / PIQP，默认 PIQP。
运行态诊断包括 `reference_policy` / `runtime_status`；多臂接口包括
`load_scene(..., controlled_arm_index)`、`set_external_robot_joints` 和 `barrier_clearance_at`。

实时环、编解码、套接字都在 C++。存根：`scripts/generate_stubs_with_docs.py`。

### 9.1 错误约定

C++ 侧一切可失败操作走 `Result<T>`：`ErrorCode` + 消息（`include/microi_mpc/error.h`）。Python 侧同一错误抛 `microi_mpc.Error`（`RuntimeError` 子类）：`str(err)` 是 `"CodeName: message"`，`err.code` 是机器可读码，`error_code_to_string(code)` 换回名字。

约定：

- 消息必须自足：带值、带轴号、带界限。例：`Regulate goal is outside the position box: joint 3 value 3.5 rad outside [-2.5, 2.5]`。

- 会话顺序错误（configure / loadScene / setGoal 没先调）用 `kSessionNotReady`。

- 几何上不可行（目标/起点在碰撞里、直线穿障）用 `kInfeasible`，不是 `kInvalidArgument` 或 `kSolverFailed`。

- 场景几何不完整是硬错误：声明的片段注册失败直接报 `kModelError`；法兰工具 URDF 坏了才允许跳过，但必须调用 `mora::LogWarn`，不允许静默丢弃几何。

---

## 10. 测试与示例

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
| `example/python/realtime.py` | `--strategy regulate` 是同一条 C++ 实时环的 Python 封装；`--strategy psf` 是 PSF（`reference_strategy = MIR` + `update_target()`，`--mode direct\|optimize-fast\|optimize\|predictive`，默认 optimize）。`--plot` 写出每步命令态的最小距离和各轴指令的位置、速度、加速度、加加速度 |
| `example/python/dual_arm.py` | 双臂 P2P：`--case N` 选 `dual_arm_cases.py` 的 100 个预定义点位（`--list-cases` 列表，1 号为原交叉点对；全部在 `--reference direct --backend piqp` 下以 6d 与 12d 预跑并到达，生成/复核见 `tools/gen_dual_arm_cases.py` 与 `tools/check_dual_arm_cases.py`）；`--mode direct`（12 维直连基线）|`6d`|`12d`（统一 12 轴 QP）；`--reference regulate|direct|optimize-fast|optimize|predictive`、`--bench`、`--no-cbf`、`--no-brake-margin`、回放默认开（`--no-viz` 关闭）（`dual_arm_common.py` 为共享实现；`SPEED_SCALE` 缩放 URDF v/a/j，MIR `speed_scale=1`） |
| `example/python/rrt_track_pipeline.py` | 离线 RRT 链 → MIR 逐点参考 + settle（停稳条件）切换（`SETTLE_RAD` / `SETTLE_VEL`（速度差）/ `SETTLE_PACKETS` / `SETTLE_MAX_STEPS` 可配）→ Track 执行；CBF 事件时重定时当前点 |

---

### 10.1 静态轨迹的三维回放

`microi_mpc_scene_viz <scene_dir> --path command.csv --no-decimate` 按 CSV 的关节
采样调用 MORA 正运动学，绘制工具中心点（TCP）的世界坐标折线。整条轨迹使用一个
`GL_LINE_STRIP` 图元，避免密集采样被拆成大量独立短线后，受 OpenSceneGraph 的小尺寸
图元剔除影响而显示缺段。`--no-decimate` 保留 CSV 全部采样，查看器不再额外降采样。
折线仅连接已有采样位置，不代表两点之间的机器人连续扫掠体。

重复 `--path` 可载入多条轨迹；上下键同步选择可见折线和机器人执行的轨迹，左右键逐点
查看，`--seek N` 可从指定采样打开。默认线条参与深度测试，因此会被机器人和机台遮挡。
加 `--trace-overlay` 可让所选折线穿透显示，方便检查完整形状；此选项仅用于静态
`--path` 回放，不改变场景、碰撞检查、轨迹数据或求解器。动态及多臂 `--track` 回放
继续使用原有 MORA 绘制链路。

### 10.2 独立 N=32 组的多个目标

编辑 `example/python/optimized_targets.json` 的 `start` 和 `targets`，每个目标为六个
URDF 关节角，单位 rad。目标按 `start → targets[0] → targets[1] → …` 串联，
每段以前一段到达后的实际 q/v/a 为初态。`start` 只用于序列开头一次。
默认示例保留 `realtime.py` 的旧 `START` 和首个旧 `GOAL`，再接八组左/右前后上下
框外/框内目标，共 17 个目标，框内位置各不相同。阻挡按未避障 MIR 运动中的
整臂/环境干涉判断，不要求 TCP 连线穿过障碍；每段实际运动另作原几何 1 ms 复核。
当前 JSON 要求 q/v/a 停稳阈值连续满足五周期，跨目标保留实际提交状态。
运行：

```bash
bash build-deps/run_microimpc.sh python3 tools/run_optimized_sequence.py
```

入口按需构建 `build-deps/n32-cg-polish-hessian/native/run_target_sequence`，使用配套
`n32-cg-polish-hessian/product-install`，公开头文件须全部匹配。默认仍为恒定 30 mm 环境净空，
`--terminal-clearance-mm 20` 可显式测试远端 20 mm，`--clearance-full-steps` 设置
近端完整阈值保留步数。该递减机制未被采用为默认；QP 与完整候选验收共用同一曲线，
自碰撞保持 1 mm。结果见
[环境场 §33](environment_bspline.md#33-多目标组的近端-30-mm远端-20-mm-净空2026-11-10)。
默认最多三次半步回溯，
小步可行跟踪代价余量为 1e-7；两个库选项仍默认关闭。Python 配置、导出并打开查看器，
控制周期由 C++ 执行。
查询默认采用逐位核验的 8³ 系数分块、32 点预取与按需初始化支持缓存；八个工作线程共享
只读系数，不缓存不同姿态的几何答案。自碰撞使用球对完整最小距离专用内核、启动时
球 AABB 面积代价分树，使用局部刚体球包围体完整遍历以省去世界 AABB refit，复用当前
姿态雅可比并直接构造约束行。场查询显式启用精确 FP64 SIMD 和同次支持复用。
`--baseline-rigid-queries` 保留上一轮已采用配置，仅关闭刚体球/SIMD/纯运动学与批内快照项；
`--baseline-self-queries` 保留分块环境查询，关闭后续自碰撞/成行及刚体查询优化；
`--baseline-queries` 同时关闭这些选项，恢复原线性系数布局与缓存配置。
首次生成分块缓存另需约 3.32 GiB 磁盘，后续启动校验缓存 SHA-256；准备工作不计入周期。
距离查询同输入三轮测量见 [环境场 §29](environment_bspline.md#29-距离查询的存储分块与预取2026-11-09)。
新增自碰撞对照见 [环境场 §30](environment_bspline.md#30-球对完整最小距离与查询成行加速2026-11-09)，
前轮额外 26.1% 完整查询收益见 [环境场 §31](environment_bspline.md#31-刚体球层次与精确-simd-查询2026-11-09)。
当前独立入口采用仿射系数下界、全局最小值筛选排序、七后台线程加调用线程的八路
动态查询，块大小为 1；`field_detail_timing=false` 只关闭内核逐段计时，周期和环境/
自碰撞阶段计时保留。三轮完整查询平均再降 20.743%，环境阶段降 32.733%，最终
距离和梯度仍为原 FP64 求值。使用 `--baseline-environment-queries` 保留全部前轮
优化并关闭本轮新增项；复现为 `python3 tools/benchmark_environment_queries.py`。
见 [环境场 §32](environment_bspline.md#32-环境查询的仿射下界与调用线程参与2026-11-09)。
`--fast-geometry-queries` 显式启用当前位姿的空间 Jacobian 变换、FP64 四球心变换、自碰撞相对
Jacobian、近子树优先和按需更新世界包围球、单球初始上界及共享球心单次验证/打包。
它们保留完整下界扫描和球对遍历。三轮同输入几何批查询平均 1.276→1.133 ms，
额外降低 11.2%；距离和身份一致，Jacobian 差异不超过 1.12e-15。
完整闭环峰值没有一致改善，因此最新项默认关闭。
`--baseline-geometry-queries` 保留 §32 及更早的优化，与当前默认一致。
更早的 baseline 参数也会关闭依赖它们的后续项。复现完整同输入对比：

```bash
python3 tools/benchmark_geometry_queries.py --output-dir build-deps/query10-reproduce
```

该脚本要求当前 17 目标的完整捕获文件，默认复用
`build-deps/query-acceleration/queries.bin`；它不生成新运动。
机制、原几何复核及完整周期结果见
[环境场 §35](environment_bspline.md#35-当前位姿导数球心复用与按需层次更新2026-11-10)。
`--qp-profile feasible8` 是额外的 N=32 有限内点实验：8 次内点、32 次原 jerk
可行性投影，预测变化不超过 5e-4 rad 且硬约束完全满足时允许 1e-4 的跟踪代价
增加。全部硬行、解析限幅、非线性几何和停稳条件不变，截断解不标为最优收敛。
该配置保留 MORA 原始导数运算顺序，不能与 `--fast-geometry-queries` 或更早的
baseline 查询参数混用。它目前未通过重复 16 ms 验证，正式入口观测最大为
26.322 ms，默认关闭。`--uclamp-min 1024` 仅给原生子进程
及其线程设置可选性能提示，启动后核对每个线程的请求/生效值；不改变系统调频器
或实时优先级，也不代表获得实时调度保证。实验过程见
[最大延迟研究 §19](max_latency_strategy_research.md#19-有限内点预测小步验收及约束尺度组合2026-11-10验证中)。
`--qp-profile working_set8` 进一步使用七路查询、原生工作集 QP、二次目标行提示
及 Hessian 加权的完整硬行修正，保留 MORA 原导数运算顺序、全部原硬约束和验收。
在当前 17 目标、N=32、512 ms 离线序列中，三轮加首轮/正式入口共 9345 周期
观测最大 15.243 ms，全部到达并通过原几何 1 ms 与提交三次轨迹极值审核。
该配置显式选择，原默认 QP/查询配置不变；不是 WCET 或柜控发送路径上界。

```bash
bash build-deps/run_microimpc.sh python3 tools/run_optimized_sequence.py \
  --qp-profile working_set8 --no-viz --output-dir build-deps/working-set-example
```

去掉 `--no-viz` 可连续播放此次完整参考/实际轨迹。实现和测量范围见
[预测几何 §20.10](prediction_geometry.md#2010-工作集-qp-的完整硬行修正实验)及
[工作集验证报告](../assets/environment_fields/c12a_frame_30mm/working_set_repair_validation.json)。
默认计算后自动连续播放完整序列，上下键只切换完整参考轨迹/实际轨迹；空格暂停或继续，
R 从头播放，左右键暂停并点动，终点自动暂停。每个目标显示一个编号。
`--replay-only` 直接播放与当前目标文件及时域匹配的已保存结果，`--no-viz` 只计算并导出。
查看器按需构建在 `build-deps/n32-cg-polish-hessian/viewer/`，来源为 `tools/trajectory_viz/`。
输出位于 `example/python/output/optimized_sequence/`。各目标达到配置的 q/v/a
停稳阈值后，才切换下一目标；失败或超出该目标的周期上限就终止序列。
峰值优化实测见 [环境场 §28](environment_bspline.md#28-多目标峰值剖析与有界回溯2026-11-09)。
停稳设置、求解代价差异和验证边界见 [环境场 §27](environment_bspline.md#27-多个关节目标依次停稳与连续回放2026-11-09)。

## 11. 实机

1. `AgilebotRealtimeClient`：默认 TCP :5604 / UDP :5605。实机上 16 × 1 ms、16 ms QP 窗、恒定 jerk 填充。

2. 参考与命令均为 rad；线上按协议换算。不要用运动中的 servo 作为第一包。

3. 起点：`--start` / `START`。

4. 下一窗口的初始状态 = 实际发出的最后一帧。失败回滚、二类停止。

5. 校验：逐个 1 ms frame 检查解析 q/v/a/j 关节限幅范围。碰撞只在 QP 预测点（QP 时域上的离散时刻，每个预测点间隔一个控制窗）检查。看 `SegmentDiagnostics::work_ms`。

6. 四步验收（`--hold` → `--replay-deg` → `--delta-deg` → `--cbf`）的完整说明见 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) §6。
