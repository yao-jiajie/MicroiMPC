# 几何与运动学引擎（MORA）依赖需求与接口改进清单

## 摘要

本清单列举 **MicroiMPC** 在构建完整工业级手眼协同运动控制系统时，对底层几何与运动学引擎（**MORA / cpp_mora**）的核心功能依赖、接口缺口及演进需求。

控制库严格遵循关节空间闭环原则，不重复实现点云降采样、网格凸分解或底层包围盒树结构。几何层的数学交互严格受限于两个物理量：构型空间带符号欧氏距离 $h(q)$ 及其一阶雅可比梯度 $\nabla_q h(q)$。

---

## 1. 跨库功能分工与数据流拓扑

```text
  【外部感知输入】
  3D 相机稠密点云 / 深度图
          │
          ▼
┌────────────────── MORA 几何与运动学核心层 ──────────────────┐
│  • 点云统计滤波、连杆自干涉剔除、障碍物聚类分割              │
│  • 在线凸分解 (V-HACD / CoACD) -> 生成 ConvexShape 凸包组   │
│  • 动态环境管理: ReplaceSource("camera", hulls)             │
│  • 双缓冲内存管理: 输出不可变 PlanEnvironment 快照指针      │
│  • 逆运动学求解: ComputeClosestIK (以当前指令位形为种子)     │
└──────────────────────────────┬───────────────────────────────┘
                               │ 传递快照指针与关节目标 q_g
                               ▼
┌────────────────── MicroiMPC 实时控制内核 ──────────────────┐
│  • 基于快照执行全局最近对距离查询 DetectCollision            │
│  • 点雅可比投影: \nabla_q h = J_v^T \hat{n}                │
│  • 建立窗口常加加速度二次规划 (QP) 与控制屏障函数 (CBF)     │
└─────────────────────────────────────────────────────────────┘
```

| 核心功能项 | MORA 职责范畴 | MicroiMPC 职责范畴 | 交互契约要求 |
| :--- | :--- | :--- | :--- |
| **静态工作站模型** | 读取 CAD / URDF 凸包网格 | `SceneLoader` 解析装载 | 统一多面体分组命名 |
| **末端逆运动学 (IK)** | 数值 IK 迭代求解器 | 封装 `setCartesianGoal` 接口 | 严格以 $q_{\mathrm{cmd}}$ 为求解初值 |
| **带符号距离与见证点** | FCL 层次包围盒碰撞检测 | 构建离散 CBF 屏障约束行 | **必须配置 `early_exit = false`** |
| **法向雅可比 $\nabla_q h$** | 计算见证点线速度雅可比 $J_v$ | 矩阵内积组合：$J_v^\top \hat{n}$ | 避免在底层数值差分 $\partial d/\partial q$ |
| **在线凸分解** | 实现点云到凸多面体映射 | 严禁引入点云处理依赖 | 输出凸体数量须有确定性上限 |
| **动态环境快照** | 实现双缓冲不可变句柄切换 | 实时线程无锁获取快照指针 | 严禁在 16 ms 控制路径上发生动态内存申请 |

---

## 2. 阻碍生产闭环的三个关键缺口（P0 级需求）

### 2.1 阻塞点 1：实时路径上的动态内存分配（Heap Allocation on Hot Path）
- **现状缺陷**：当前 MORA 的 `DetectCollision()` 在每次执行多面体接触遍历时，内部涉及 `std::vector` 动态扩容与临时接触点对象的堆内存分配（`malloc`）；
- **演进需求**：为实时控制线程提供**完全预分配的工作区内存块（Preallocated Collision Workspace）**，实现查询全过程零动态内存申请。

### 2.2 阻塞点 2：缺少不可变场景快照机制（Immutable PlanEnvironment Snapshot）
- **现状缺陷**：MORA 仅提供全局可变的 `PlanEnvironment` 单例对象。外部异步感知线程在执行 `AddObject` / `RemoveObject` 时，会直接修改底层层次包围盒树结构，引发与实时控制线程的数据竞争；
- **演进需求**：实现写时复制（Copy-on-Write）或双缓冲机制，当感知线程完成一帧凸分解后，原子发布不可变的场景快照指针。

### 2.3 阻塞点 3：C++ 级在线近似凸分解算法（Real-Time Convex Decomposition）
- **现状缺陷**：C++ 核心库未集成轻量级凸分解算子，导致稠密点云无法在毫秒级转换为合规的凸多面体基元；
- **演进需求**：集成轻量级 V-HACD 或 CoACD 算子，支持输入稠密点云后在 $50 \sim 100\,\mathrm{ms}$ 内输出数量受限（如 $\le 16$ 个）的保守外接凸包集合。
- 命名动态层（`camera` 热替换、不碰静态 CAD）
- 写线程与读线程之间的原子环境快照
- 预分配的 `DetectCollision` 工作区
- 相机 / 深度实时接入、手眼标定（外参可留在调用方）

### 3.1 0.1.0 的位姿更新不被这些缺口阻塞

0.1.0 不处理点云，也不增删或改变障碍形状，只更新启动时已有对象的世界位姿。现有 MORA 已足够：`ObjectsBase::SetTransform()` 更新 FCL transform/AABB 并标记对象 dirty，下一次 `DetectCollision()` 会先执行 `CollisionChecker::Update()` 刷新 broadphase。

并发上仍不能从慢线程直接改实时层的环境。MicroiMPC 的做法是慢线程只发布普通位姿帧，由独占 `PlanEnvironment` 的 16 ms 实时线程在窗口开始时调用 `SetTransform()`。因此 0.1.0 不要求 `ReplaceSource`、读者快照或在线凸分解；这些仍是后续点云版本的 P0。

可视化不是同一种能力。MORA 已提供 `PathVisualizationTrack`：viewer 启动前接收机器人路径和逐索引完整障碍快照，Left/Right 原子切换机器人与障碍。它不提供 Live buffer、后台 producer 或自动播放，也不跨线程读取实时层的 `PlanEnvironment`。当前 tracked loader 不登记 `ObjectGroup` 组节点，因此复杂动态设备的整组点动仍需 MORA 补 group-level tracked node；MIM 合成 box/sphere 使用直接命名对象。

## 4. TODO

### P0 — 没有这些，动态障碍接不上

#### 4.1 在线凸分解（C++ core）

| 项 | 约定 |
| --- | --- |
| 输入 | 世界系点云（`Eigen::Matrix3Xd` 或已有 `PointCloud`） |
| 输出 | 若干 `ConvexShape` / 凸 `MeshObject`（每个点簇多块，不是一个外包凸包） |
| 碰撞 | 进 FCL `Convex`，能执行穷举最近对，和 CAD 凸块同一路径 |
| 预算 | 几十到几百 ms，感知线程，允许分配 |
| 不要 | 用 OcTree 当 CBF 输出；只开放 Python COACD / VHACD |

先用离线 PLY 实现「分解 → 距离查询」这条流程，再接实时点云。

#### 4.2 命名动态层

静态 CAD 一次 `LoadFromFile`，之后不被相机帧覆盖。

```text
ReplaceSource("camera", hulls)   // 原子替换这一路来源
ClearSource("camera")
```

现在改形状只能 `Remove` + `Add`，查询中途会新旧混叠。

#### 4.3 读者快照

分解线程写下一帧，实时层 16 ms 窗口读上一帧。需要双缓冲或克隆出一份**固定不变**的 `PlanEnvironment`。`DetectCollision` 不能和 `Add`/`Remove` 争抢同一棵 FCL 树。`ParallelClone` 是给规划并行用的，要单独约定：「动态层替换后，读者拿到的是完整快照」。线程约定见 [threads.md](threads.md) §6。

### P1 — 查询要配得上 CBF

#### 4.4 动态障碍强制走凸块距离

标了 `camera` 的几何，`calculate_distance + contacts` 必须在 Convex 上计算。OcTree 可以留作粗占用 / 规划布尔碰撞，但要能关闭「用 octree 当最近对」。

#### 4.5 `DetectCollision` 少分配

本库每个窗口都调用，现在会分配内存。16 ms 预算里完整查询约 0.7 ms 是计算时间，malloc 会造成耗时抖动。要预分配 contact 缓冲、可复用的 distance request。

#### 4.6 C12A IK 约定（能力已有，差约定）

- 种子 = 调用方给的参考关节（本库传**当前命令**，不是伺服）
- 失败返回 `IKStatus`，不要偷偷给一组离种子很远的解
- `ComputeClosestIK(..., continuous=false)` 必须落在关节盒内

本库 `setCartesianGoal` 只包这一层，不重写 IK。

### P2 — 点云怎么进 MORA

相机驱动可以仍在外面。手眼标定可以仍在调用方。

#### 4.7 世界系点云入口

`IngestPointCloud(source_id, points, T_world)` 或原位 `SetPoints`。现在构造后不能改点，每帧只能新建 `PointCloudObject`。

#### 4.8 去机器人自身

分解前用当前 $q$ 把臂 / 工具占用的点去掉，否则凸包会包住自己。MORA 已有机器人碰撞体，这步放环境侧。

#### 4.9 深度帧 + 外参（增强，不当 P0）

MORA 至少收「已经变到世界系的点」。若把深度帧和相机外参也收进来，当增强。

### P3 — 以后

- 增量分解（只更新发生变化的那几块）
- 动态层变化后的 RRT / 经验库修复（用于选择绕行方向）
- 感知驱动的自动重规划循环

## 5. 不要做

| 不要 | 原因 |
| --- | --- |
| 在 MORA 里算 $\partial d/\partial q$ | 本库已有 $J_v^\top n$ |
| 把点云 OcTree 当 CBF 主几何 | 法向不稳定 |
| 在 MicroiMPC 再实现凸分解 / 场景图 | 环境归 MORA |
| 用 `Remove`+`Add` 当作热更新 | 查询会看到新旧混叠 |

查询 / IK 里的线程与并行要求（不擅自开线程池、不按调用方传入的 `pthread_t` 跑查询）见 [threads.md](threads.md) §6。

## 6. 本库等接口之后做什么

| MORA 交付 | 本库改动 |
| --- | --- |
| `ReplaceSource` + 快照指针 | `CollisionQuery` 读快照，不再假定 `loadScene` 一次调用后就永远有效 |
| C++ 凸分解 + 凸块距离 | CBF 安全约束行的公式不变 |
| 约定好的 C12A IK | `setCartesianGoal` → `setGoal` |
| 预分配查询 | 16 ms 窗口里减少抖动 |
