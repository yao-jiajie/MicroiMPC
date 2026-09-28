# MicroiMPC

<!-- markdownlint-disable MD060 -->

[![Version](https://img.shields.io/badge/version-0.5.0-2ea44f)](CHANGELOG.md)
[![C++17](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)](https://en.cppreference.com/w/cpp/17)

**MicroiMPC**（工程标识 `microi_mpc`）是面向 **JBT（Agilebot GBT）C12A** 的 **C++17 关节空间运动库**：手眼协同的目标先变成关节目标，再由位置层 MPC + CBF 下发 1 ms 关节位置流。默认关节限幅来自 C12A URDF；单位为 **rad / m**。

产品定义见 [docs/product.md](docs/product.md)。阅读顺序见 [docs/README.md](docs/README.md)。

当前能跑：关节 `setGoal`、可停目标镇定（SGR）、移动参考跟踪（PSF，默认关闭）、`MirRealtimeSource`（控制周期上同步生成的 MIR 实时信号跟踪）、跟踪层 CBF（开 CBF 即 SCM；0.5.0 起制动裕度计入动态障碍与分实例对方臂的外生法向速度）、离线 RRT 路点链（`RrtPlanner` + `walkViaChain`）、`AgilebotRealtimeClient` / `RealtimeLoop`、双臂 6d / 12d 演示，以及固定形状/数量动态障碍的世界位姿与 twist 更新。QP 默认 PIQP，Clarabel / OSQP 可切换；SCP 重线性化默认关闭。笛卡尔逆解入口、在线规划线程、动态场景拓扑替换、点云凸分解还没有。

## 快速开始

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

```bash
# 直连 P2P + CBF（仓库自带 C12A 场景，无需配置）
./build/example/microi_mpc_direct_p2p_cbf

# Regulate 上柜封装：先 scene_viz，再按 CONTROLLER_IP 发送
python3 example/python/realtime.py --strategy regulate

# PSF 跟踪：--plot 写出每步最小距离和各轴指令的 q / v / a / jerk
python3 example/python/realtime.py --strategy psf --mode direct --plot

# 固定拓扑动态障碍闭环 + MORA Left/Right 同步点动
python3 example/python/dynamic_obstacle_cbf.py
```

默认 cell id：`machine_2042522135246671872`（C12A）。机台 `2042523149043503104` 按
URDF 声明的凸包片段加载（与 planning 一致），不需要排除。

## Python 绑定

依赖系统已安装的 **MORA ≥ 1.6 / Eigen / OSQP**，以及 `pybind11>=3.0.4`。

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
- **默认机型**：JBT C12A（`getJbtC12aDefaultLimits()`）。
- **单位**：库内 **rad / m**。
- **协议**：Agilebot 实时轨迹，固定 1 ms 采样。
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
