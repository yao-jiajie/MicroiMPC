# MicroiMPC 技术文档

构建、公开 API、测试与示例。产品与算法不在这里（[product.md](product.md)、[regulate.md](regulate.md)）。

版本宏：`MICROI_MPC_VERSION` 与 CMake / `pyproject.toml` 对齐为 **0.4.0**。

命名：

| 项 | 值 |
| --- | --- |
| 产品名 | MicroiMPC |
| CMake / 库 / 命名空间 | `microi_mpc` |
| 主类 | `microi_mpc::MicroiMPC` |
| include | `include/microi_mpc/` |
| Python 模块 | `microi_mpc`（惯例 `import microi_mpc as mim`） |

---

## 1. 依赖与构建

| 依赖 | 说明 |
| --- | --- |
| CMake ≥ 3.18、C++17 | 必需 |
| Eigen3 ≥ 3.4 | 必需（`EIGEN_MPL2_ONLY`） |
| OSQP（二次规划求解器） | 必需（窗口 QP（二次规划）产品默认；可选 Clarabel 对照见 [clarabel.md](clarabel.md)） |
| MORA（提供机器人运动学与碰撞查询的库，[cpp_mora](https://gitlab.svfactory.com/isc/se/cpp_mora)） | 必需（正/逆运动学（FK / IK）、碰撞）；构建 viewer 还需 OSG（OpenSceneGraph，三维可视化库）版及 `VisualObjectPose` / `PathVisualizationTrack` / `SetTracks` API |
| microi_ruckig ≥ 1.3（[MicroiRuckig](https://gitlab.svfactory.com/isc/se/MicroiRuckig)） | 必需（`mirPlan`）：只生成参考轨迹——终点停稳、离线时间参数化、对照基准；不进每窗 QP |
| OpenSceneGraph | 默认 ON（`MICROI_MPC_BUILD_VIZ`） |
| GTest / pybind11 ≥ 3.0.4 | 测试 / Python |
| nng | 必需：Agilebot client 的 RPC（远程过程调用）`ws://:5600`；优先系统 `libnng-dev`，否则自动 FetchContent v1.8.0 |

构建选项（CMake）：

| 选项 | 默认 | 说明 |
| --- | --- | --- |
| `MICROI_MPC_BUILD_TESTS` | ON | C++ GTest |
| `MICROI_MPC_BUILD_EXAMPLES` | ON | `example/` 可执行 / 可视化 |
| `MICROI_MPC_BUILD_PYTHON_MODULE` | OFF | pybind11 模块 |
| `MICROI_MPC_INSTALL_CPP` | OFF | 安装 C++ 库与头（构建 Python 模块时也可开） |
| `MICROI_MPC_BUILD_VIZ` | ON | OSG 离线 viewer，需 MORA 带 OSG；无 OSG 时置 OFF |
| `MICROI_MPC_ENABLE_SANITIZERS` | OFF | ASan + UBSan |
| `MICROI_MPC_BUNDLE_RUNTIME_LIBS` | OFF | wheel 旁打包 MORA/OSQP 等非发行版运行库 |
| `MICROI_MPC_BUILD_CLARABEL` | OFF | 可选 Clarabel QP 后端（实验；产品默认仍是 OSQP） |

`pyproject.toml` 固定 `BUILD_PYTHON_MODULE=ON` / `BUILD_TESTS=OFF` / `BUILD_EXAMPLES=OFF` / `BUILD_VIZ=ON` / `BUNDLE_RUNTIME_LIBS=ON`；MORA 不带 OSG 时 wheel 构建需本地覆盖 `MICROI_MPC_BUILD_VIZ=OFF`（CI 已覆盖）。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
pip install -e .
```

建议用解释器绑定的形式安装，避免多个 `pip3` 或不同终端 PATH 指向不同环境：

```bash
python3 -m pip --version
python3 -m pip install .
```

`pip install .` 使用 PEP 517 build isolation。它会创建临时构建环境、解析构建依赖，并完整执行 CMake 和打包；没有终端输出的阶段可能持续较久。

确认当前环境已安装 `pyproject.toml` 的 build-system 依赖后，开发机可以运行 `python3 -m pip install . --no-build-isolation -v`，以显示详细进度并避免重复创建隔离环境。

不同 VS Code 终端速度不一致时，先比较 `command -v python3`、`python3 -m pip --version` 和相关环境变量。不要在 shell 启动文件中使用 `export PYTHONPATH=$(pwd)`，否则每个终端会根据启动目录得到不同的导入路径。

MIM（本库 MicroiMPC）动态避障 + MORA indexed-track 回放（默认左/右键同步逐帧，需要带 OSG 和 `PathVisualizationTrack` API 的 MORA）：

```bash
python3 example/python/dynamic_obstacle_cbf.py --shape sphere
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

`JointPosition` = `std::array<double, 9>`，前 6 为臂轴，单位 rad。

| 常量 | 值 |
| --- | --- |
| `kDefaultControlPeriodSeconds` | 0.004（离线 / 单点路径；**不是** GBT（Agilebot）线周期） |
| `kAgilebotSamplePeriodSeconds` | 0.001 |
| `kAgilebotSegmentPeriodSeconds` | 0.016（16 × 1 ms，即 16 个 1 ms 采样点） |
| `kDefaultMpcHorizon` | 16 |
| `kNumArmAxes` / `kMaxAxes` | 6 / 9 |

---

## 4. `MicroiMPC`

| 方法 | 说明 |
| --- | --- |
| `loadRobotModel(urdf)` / `loadDualArmModel(urdf_a, urdf_b)` | 加载 MORA URDF；dual 版本组合成单个 12 轴模型（命令轴 0-5 左臂、6-11 右臂） |
| `configure(config)` | 建 MPC（模型预测控制）/ Safety / Estimator；CBF（控制屏障函数，衡量离碰撞还有多少安全余量的函数）行容量在此固定；由 `config.reference_policy` 统一决定 QP 的参考量解释方式与 Track 输入（旧 `track.enabled` / `mpc.reference_mode` 仍兼容解析） |
| `loadScene(dir, options)` | 装载场景（开 CBF 时必做）；`controlled_arm_index` 选择本实例驱动的臂，其余臂作为碰撞几何；`drive_all_arms=true` 时本实例同时驱动全部臂，CBF 行给出各臂梯度块 |
| `reset(q0_rad)` | 重置 command 历史；清 Track/Fallback 状态 |
| `setGoal(q_rad)` | 关节目标；超出关节限幅就拒绝；选择 Regulate 参考策略 |
| `submitTrackReference(window)` | 慢线程提交一窗移动参考轨迹；返回拒绝原因（0 = 接受），只保留最新一帧 |
| `trackReferenceDiagnostics()` / `trackRejoinRejections()` | 参考窗口缓存（单生产者、单消费者、只保留最新一帧）计数 / 回退后无法重新接续而被丢弃的窗口数 |
| `referencePolicy()` | 参考策略 `ReferencePolicy::{Regulate, Track}` |
| `executionState()` | 安全执行状态 `ExecutionState::{Following, Deviating, FallbackBraking, Held}` |
| `runtimeStatus()` | 正交状态 + 上一提交窗诊断（`backup_valid` / age / deviation / slack / sequence） |
| `barrierClearanceAt(q_rad)` / `setExternalRobotJoints(arm_index, q_rad)` | 最近接触对 `(h, 真实距离, pair)` / 每窗刷新多臂场景里其他臂的关节位形 |
| `controlMode()` | 兼容用的简化视图 `ControlMode::{Regulate, Track, Fallback}`；新代码用上面三个 |
| `pushServoObservation(q_rad)` | 可选反馈 |
| `computeStep()` | 取走缓存中的最新帧 → 查询 → MPC → 限幅 → 回退验证 → pushCommand |

没有 `setCartesianGoal`。笛卡尔先 MORA 逆解再 `setGoal`。没有 `setGoal` 且没有 Track 参考时 `computeStep()` 返回 `kSessionNotReady`；Track 配置下未收到参考时按当前 command 保持。`max_slack` 升高时，由调用方更换目标或停止。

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
auto& r = step.value;  // r.reference_policy / r.execution_state / r.mode (兼容)
                       // r.max_slack / r.backup_valid / r.reference_age_s
```

Track（默认关，`cfg.reference_policy = ReferencePolicy::kTrack`）：

```cpp
cfg.reference_policy = microi_mpc::ReferencePolicy::kTrack;
cfg.track.verify_backup = true;       // 每窗从提交末端验证刹停推演
cfg.track.deviation_budget_rad = 0.05;
cfg.track.stale_after_s = 0.6;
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

已导出：配置与 runtime、`mir_plan` / `mir_plan_states` / `mir_plan_csv`（起始/终端状态 `start_velocity` / `start_acceleration` / `goal_velocity` / `goal_acceleration` 均可选；多点路径可用 `optimize_intermediate_states=True` 固定路点位置并优化中间点通过速度/加速度）、线编解码、`WorkspacePlanner`、`AgilebotRealtimeClient` / `RecordingTransport` / `RealtimeLoop`、场景 `load_site_config` / `resolve_scene_dir` / `inspect_scene`；0.3.0 Track：`ReferenceMode` / `ControlMode`（兼容视图）/ `ReferenceRejectReason`、`TrackConfig`、`NominalState` / `NominalWindow`、`MirNominalSource`、`MicroiMPC.submit_track_reference` / `track_reference_diagnostics` / `control_mode`；0.4.0：`MirRealtimeSource` / `MirRealtimeSourceConfig`、`QpBackend`（可选 Clarabel）；参考策略与执行状态：`MicroiMPCConfig.reference_policy`、`ReferencePolicy` / `ExecutionState` / `RuntimeStatus`、`MicroiMPC.reference_policy` / `execution_state` / `runtime_status`；多臂场景：`load_scene(..., controlled_arm_index)`、`set_external_robot_joints`、`barrier_clearance_at` / `BarrierClearance`、`SceneInfo.arm_device_ids` / `controlled_arm_index`。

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
| `PositionMpcTest` / `CbfMpcTest` | QP 与安全约束行 |
| `RegulateSetpointTest` | 可停车区间与目标投影 |
| `NominalReferenceTest` / `StoppableBackupTest` | Track 参考校验与制动推演 |
| `TrackModeTest` / `MicroiMpcTrackTest` | `ReferenceMode::kTrack` 与运行时参考策略 × 执行状态组合（含兼容视图映射） |
| `RrtPlannerTest` / `RrtRegulateWalkTest` | 离线 RRT（快速扩展随机树）链与逐个路点执行 |
| `DualArmSceneTest` | 双臂场景装载（controlled arm、`SetBaseTransform`）、external joints 驱动臂间 CBF、共享区 runtime 互斥 |
| `DualArm12DTest` | 12 轴统一系统：几何与两实例一致、臂-臂 CBF 行含双臂 Jacobian 块、交叉 P2P（点到点）无 CBF 时深度穿透、有 CBF 时到达 |
| `DynamicObstaclesTest` | 固定形状障碍的位姿缓存 |
| `RealtimeLoopTest` | 模拟总线：1 点与 16 点、回滚、取帧 |
| `AgilebotCodecTest` | 线帧与 ACK |
| `microi_mpc_regulate_realtime` | 实机 / `--dry-run` |
| `example/python/regulate_realtime.py` | 同一条 C++ 实时环的 Python 封装 |
| `example/python/track_realtime.py` | Track 参考轨迹窗口（nominal，即 MIR 生成的期望轨迹；`NominalWindow`）→ 缓存 → SCM（SGR 可停设定点调节 + CBF）跟踪演示 |
| `example/python/dual_arm.py` | 双臂 P2P（交叉点对）：`--mode direct`（12 维直连基线，中途深度穿透 −32 mm）|`6d`（两实例 Track + 事件重规划，到达 +28.7 mm）|`12d`（统一 12 轴 QP，到达 +45.4 mm）；`--reference track|sgr`（12d）、`--bench`、`--no-cbf`、`--viz`（`dual_arm_common.py` 为共享实现；`SPEED_SCALE` 缩放 URDF v/a/j，MIR `speed_scale=1`） |
| `example/python/rrt_track_pipeline.py` | 离线 RRT 链 → MIR 逐点参考 + settle（停稳条件）切换（`SETTLE_RAD` / `SETTLE_VEL`（速度差）/ `SETTLE_PACKETS` / `SETTLE_MAX_STEPS` 可配）→ Track 执行；CBF 事件时重定时当前点 |

---

## 7. 实机

1. `AgilebotRealtimeClient`：默认 TCP :5604 / UDP :5605。实机上 16 × 1 ms、16 ms QP 窗、恒定 jerk 填充。

2. 参考与命令均为 rad；线上按协议换算。不要用运动中的 servo 作为第一包。

3. 起点：`--start` / `START`。

4. 下一窗口的初始状态 = 实际发出的最后一帧。失败回滚、二类停止。

5. 校验：逐个 1 ms frame 检查解析 q/v/a/j 关节限幅范围。碰撞只在 QP 预测点（QP 时域上的离散时刻，每个预测点间隔一个控制窗）检查。看 `SegmentDiagnostics::work_ms`。

6. 四步验收（`--hold` → `--replay-deg` → `--delta-deg` → `--cbf`）的完整说明见 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) §6。
