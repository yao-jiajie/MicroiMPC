# 环境：本库只读取，MORA 负责

环境装载、点云、凸分解、动态增删、线程快照（某一时刻场景数据的完整副本）都是 **MORA**（负责运动学、逆解和碰撞检测的库）的事情。本文只写本库要使用的约定；MORA 的缺口清单在 [mora_todo.md](mora_todo.md)。

手眼协同里，障碍和目标都可能来自 3D 相机。目标走 MORA 逆解（[product.md](product.md) §2），障碍走 MORA 环境。

## 1. 实时控制层（快层）要什么

跟踪层 CBF（控制屏障函数，用来衡量离碰撞还有多少安全余量的函数）只要一对量：

$$
h(q)=d(q)-d_{\mathrm{safe}},\qquad \nabla_q h=J_v^\top\hat n
$$

这要求 MORA 查询能给出**最近对、最近点、分离法向**。现有 `CollisionQuery` 已经按这个约定调 `PlanEnvironment::DetectCollision`（`compute_distance_early_exit = false`）。输入必须是**凸块**（机器人 link 凸包 + 环境凸体 + 法兰工具）。

点云能做占用，给不出稳定的「哪一对、朝哪边」。OcTree 距离的法向是体素伪影，不能当 CBF 主几何。所以点云必须在 MORA 里先变成凸块，再进同一条查询。

$\nabla_q h$ 由本库用 MORA 的点 Jacobian 组合得到，MORA 不必交 $\partial d/\partial q$。

## 2. 节奏

| 环节                     | 谁                 | 周期                     |
| ------------------------ | ------------------ | ------------------------ |
| 相机输出帧               | 调用方或 MORA 接入 | 传感器帧率               |
| 分解 + 写动态层 + 生成快照 | **MORA**           | 几十到几百 ms，允许分配  |
| 距离查询 + CBF + QP（二次规划） | 本库读快照         | 一个播放窗（默认 16 ms） |
| 1 ms 填充与发送          | 本库               | 实机采样（上机柜）       |

实时层不会等分解完成。障碍一动，上一周期的 $(h,\nabla h)$ 作废。分解滞后时加大安全距离或停车，不要拿过期凸块当真值。

## 3. 本库不做

- 点云 IO、滤波、分割、凸分解。
- 维护第二份场景图。
- 把 OcTree / ESDF 当实时层的主要表示。
- 在实时线程里修改 MORA 环境。
- 实现 `replaceDynamicObstacles`：等 MORA 有命名动态层和快照后，`loadScene` / `CollisionQuery` 改为读取快照指针。
