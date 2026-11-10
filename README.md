# MicroiMPC

<!-- markdownlint-disable MD060 -->

[![Version](https://img.shields.io/badge/version-0.5.0-2ea44f)](CHANGELOG.md)
[![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)](https://en.cppreference.com/w/cpp/17)

**MicroiMPC**（工程标识 `microi_mpc`）是用于机器人目标跟踪与局部避障的 **C++17 关节空间运动控制库**，面向手眼协同、视觉引导和点对点运动等场景。它接收关节目标或带时间的参考状态，在每个控制周期通过模型预测控制（MPC）求解运动命令，并用控制屏障函数（CBF）约束局部接近障碍的运动。位置、速度、加速度和加加速度（jerk）的上下界共同限制输出轨迹。

核心计算按所加载机器人模型的自由度和关节限幅配置。笛卡尔目标由调用方使用 MORA 逆运动学转换为关节目标；障碍几何与碰撞查询也由 MORA 提供。全局绕行路径由规划层选择，当前可通过离线快速扩展随机树（RRT）生成路点链，衔接规划与执行。库内使用 **rad / m**。

仓库示例和验证场景使用 JBT（Agilebot GBT）C12A，示例默认限幅来自其 URDF。当前实机传输实现为 Agilebot 实时轨迹接口，按 1 ms 采样发送命令；机器人示例和控制器接口属于具体集成配置。

产品定义见 [docs/product.md](docs/product.md)。阅读顺序见 [docs/README.md](docs/README.md)。

已实现：关节目标调节（可停目标镇定，SGR）、带时间参考跟踪（预测安全滤波，PSF）、MicroiRuckig（MIR）参考生成、局部 CBF 约束、离线 RRT 路点链、Agilebot 传输与实时循环，以及单臂和双臂示例。预注册的固定形状动态障碍支持世界位姿、线速度和角速度更新。二次规划（QP）库默认使用 PIQP，也可选择 Clarabel、OSQP 或原生 HPIPM。新增 HPIPM 静态场景路径逐预测结点更新几何，以全硬净空约束、信赖域及真实几何验收替代旧 Safety/Decay 策略；`realtime.py` 默认启用该路径。实现、限制与验证见 [预测几何求解文档](docs/prediction_geometry.md)。库内笛卡尔逆解入口、在线规划线程、动态场景拓扑替换和点云接入尚未实现。

## 快速开始

构建还需 HPIPM / BLASFEO 安装前缀，可设置
`-DMICROI_MPC_HPIPM_ROOT=/path/to/install`；本机自动发现 `build-deps/ocs2-test/install`。
依赖版本见 [构建说明](docs/prediction_geometry.md#7-使用与构建)。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

```bash
# 直连 P2P + CBF（仓库自带 C12A 场景，无需配置）
./build/example/microi_mpc_direct_p2p_cbf

# Regulate 实机示例：先显示 scene_viz，再按 CONTROLLER_IP 发送
python3 example/python/realtime.py --strategy regulate

# PSF + 原生 HPIPM 硬几何约束；--plot 写出距离和各轴 q/v/a/jerk
python3 example/python/realtime.py --backend hpipm --strategy psf --mode direct --plot
# 旧 Safety/Decay 配置对照
python3 example/python/realtime.py --backend piqp --strategy psf --mode direct --plot

# 独立 N=32 球/B 样条优化组：恒定 30 mm，保留完整候选几何检查
# 保留旧目标，再接八组方向，共 17 点；按整臂/环境干涉验证阻挡，实际运动另作净空复核
# 在 example/python/optimized_targets.json 的 targets 中追加关节目标 [rad]
bash build-deps/run_microimpc.sh python3 tools/run_optimized_sequence.py
# 直接连续播放已生成的完整轨迹；上下只切换参考/实际，空格暂停，R 重播
bash build-deps/run_microimpc.sh python3 tools/run_optimized_sequence.py --replay-only

# 显式工作集配置：当前 17 目标/N=32 离线 9345 周期观测最大 15.243 ms
# 保留全部硬行和候选验收；有限观测，不是实时发送路径或 WCET 上界
bash build-deps/run_microimpc.sh python3 tools/run_optimized_sequence.py \
  --qp-profile working_set8 --output-dir build-deps/working-set-example

# 固定拓扑动态障碍闭环 + MORA Left/Right 同步点动
python3 example/python/dynamic_obstacle_cbf.py
```

示例默认单元 ID：`machine_2042522135246671872`（C12A）。机台 `2042523149043503104` 按
URDF 声明的凸包片段加载（与 planning 一致），不需要排除。

## Python 绑定

依赖已安装的 **MORA ≥ 1.6 / MIR ≥ 1.4 / Eigen / OSQP / HPIPM / BLASFEO**，以及 `pybind11>=3.0.4`。

```bash
pip install -e .
python -m pytest tests/python -q
```

```python
import mim

cfg = mim.MicroiMPCConfig()
cfg.mpc.horizon = 16

stream = mim.MicroiMPC()
stream.configure(cfg)
stream.reset([0.0] * 6)
stream.set_goal([0.1, 0.0, 0.0, 0.0, 0.0, 0.0])  # radians
out = stream.compute_step()
```

`import mim` 与 `import microi_mpc` 是同一个模块。目标是关节 rad；笛卡尔位姿应先经 MORA 逆解再 `set_goal`。

场景：仓库自带 C12A 单元资产（`assets/machine_2042522135246671872/`，含 4 个法兰工具）。`config/scene.json` 默认 `"assets_root": "../assets"`（相对仓库解析），开箱即用；换机器 / 换单元时把本机路径写进 `config/scene.local.json`（gitignore）。`mim.load_site_config()` / `mim.resolve_scene_dir()` / `mim.inspect_scene(scene)`。

打包由 [`pyproject.toml`](pyproject.toml) 驱动。构建时生成 `microi_mpc/__init__.pyi`。

## 文档

| 文档 | 说明 |
| --------------------------------------------------------------------- | ---------------------------------- |
| [docs/README.md](docs/README.md) | 阅读地图 |
| [docs/product.md](docs/product.md) | 产品：手眼协同、关节目标、动态障碍 |
| [docs/survey.md](docs/survey.md) | 方法调研：为什么是窗口 MPC + CBF |
| [docs/regulate.md](docs/regulate.md) | 可停目标镇定 SGR / SCM（算法正文） |
| [docs/psf.md](docs/psf.md) | 预测安全滤波 PSF（移动目标跟踪） |
| [docs/prediction_geometry.md](docs/prediction_geometry.md) | 原生 HPIPM、逐结点几何更新与全硬约束验收 |
| [docs/roadmap.md](docs/roadmap.md) | 现在代码在跑什么、下一步做什么 |
| [docs/experiments.md](docs/experiments.md) | 实验与选型依据 |
| [docs/tuning.md](docs/tuning.md) | 参数地图与调参 |
| [docs/sgr_nullspace_escape.md](docs/sgr_nullspace_escape.md) | 零空间为什么不能替代换边 |
| [docs/mora_todo.md](docs/mora_todo.md) | MORA 要补的环境 / IK 缺口 |
| [docs/collision_avoidance_cbf.md](docs/collision_avoidance_cbf.md) | 屏障几何查询 |
| [docs/threads.md](docs/threads.md) | 线程角色与邮箱 |
| [docs/lecture.md](docs/lecture.md) | 入门讲义 |
| [docs/qp_solver_backends.md](docs/qp_solver_backends.md) | QP 求解器原理与对照 |
| [docs/technical.md](docs/technical.md) | 构建与 API |
| [docs/protocol_agilebot_realtime.md](docs/protocol_agilebot_realtime.md) | Agilebot 实时轨迹协议 |
| [AGENTS.md](AGENTS.md) | 给实现 / Agent 的硬规则 |

## 设计要点

- **全栈 C++**：MPC、safety、估计、发送在本库；热路径不依赖 Python。
- **目标是关节空间**：笛卡尔先走 MORA IK，不进 QP。
- **障碍是凸块**：今天离线装载，目标是相机点云在线凸分解。
- **模型配置**：自由度与关节限幅来自所加载模型；示例默认使用 C12A 限幅（`getJbtC12aDefaultLimits()`）。
- **单位**：库内 **rad / m**。
- **已实现的控制器接口**：Agilebot 实时轨迹，固定 1 ms 采样。
- **MORA / MIR 为硬依赖**：模型、碰撞、逆解、参考时间参数化都走它们。
- **Python 后置**：配置与离线实验，不进 RT 环。

## 依赖

| 依赖                                                          | 角色                                                      |
| ------------------------------------------------------------- | --------------------------------------------------------- |
| Eigen3                                                        | 线性代数                                                  |
| OSQP                                                          | 位置 MPC QP                                               |
| [cpp_mora](https://gitlab.svfactory.com/isc/se/cpp_mora)         | `SpecialRobot`、FK / IK、碰撞                           |
| [MicroiRuckig](https://gitlab.svfactory.com/isc/se/MicroiRuckig) | 参考轨迹生成（着陆 + 离线时间参数化），不进每窗 QP        |
| OpenSceneGraph                                                | 默认 `MICROI_MPC_BUILD_VIZ=ON`                       |
| nng                                                           | 可选 RPC `ws://:5600`；默认发送走 TCP :5604 / UDP :5605 |

## 安全

错误命令可导致危险运动。上机前须仿真验证，并按控制器安全规程运行。

## 许可

待定（与 Micro-I / 项目内部许可对齐后补充）。
