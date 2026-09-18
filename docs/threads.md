# 线程角色与跨库边界

实时控制路径仍在调用方的一条线程中执行，没有在线规划线程或感知线程。调用方可以用慢线程生成 `DynamicObstacleFrame`，但该线程只写普通数据缓存（单生产者、单消费者、只保留最新一帧），不接触 MORA（提供机器人运动学与碰撞查询的库）；实时线程仍独占 `PlanEnvironment`。后续加入规划或点云感知时，必须继续遵守这一所有权边界。绕行方向的选择见 [regulate.md](regulate.md) §11.1；MORA 缺口见 [mora_todo.md](mora_todo.md)。

线程划分对应统一的[设计前提](README.md#设计前提)：实时线程处理局部安全，规划线程负责全局路线。

## 1. 现在在跑什么

`RealtimeLoop::run` 占整条实时路径，都在**调用方那一条线程**上：

```text
DetectCollision → OSQP → 三次式填充 → 解析状态校验 → send / waitAck
```

没有在线规划线程、CPU 绑核或角色守卫。Regulate 在同一条实时线程中逐窗生成设定点；外部动态障碍生产者只通过缓存提交位姿帧。

当前 OSQP（二次规划求解器）使用 `OSQP_ALGEBRA_BUILTIN`（QDLDL），不是 MKL 或 CUDA 后端。ADMM（OSQP 使用的交替方向乘子法）和 polish 都在调用线程中执行，不会创建工作线程；实机示例关闭 polish。因此当前不存在 OSQP 工作线程与 MORA 查询线程竞争的问题。

MORA 环境不是线程安全的。`SetJointPosition` 会修改共享状态；并行角色必须各自持有一份 `Robot` 和 `PlanEnvironment`，通过 `SceneLoader::clone` 创建。`ParallelClone` 用于复制规划实例，不负责把单次查询调度到指定 CPU 核。

`CollisionQuery` 当前由 `computeStep()` 在实时线程中调用。现阶段应优先减少查询内部的内存分配，而不是把查询移到另一线程后再转发 $(h,\nabla h)$；后者会增加同步和数据时效问题。

## 2. 必须避免的三类并发错误

加入规划、感知或依赖库内部线程池后，需要避免以下问题：

1. **共享可变环境。** 实时控制层（快层）和规划层若共用同一棵 FCL 树，一边调用 `SetJointPosition` 或 `Add`，另一边查询距离，会产生数据竞争和未定义行为。
2. **未受控的内部线程池。** Eigen 的 OpenMP、MORA/FCL 内部并行或 MKL 后端都可能占用实时核，使 16 ms 窗口超时。当前只定义了 `EIGEN_MPL2_ONLY`，尚未通过 `EIGEN_DONT_PARALLELIZE` 或 `Eigen::setNbThreads(1)` 强制单线程。
3. **所有权不明确。** 必须明确哪些角色可以调用 MORA、修改目标或替换场景快照（某一时刻的场景数据副本），不能由多个线程直接写同一对象。

不要求 MORA 接受指定 `pthread_t` 来执行 `DetectCollision`。CPU 亲和性和线程优先级由本库及启动脚本管理；MORA 只需保证一份环境由一个线程独占，且查询过程不隐式创建工作线程。

## 3. 角色

线程由 **本库或调用方** 创建。MORA 不创建、不调度本库的线程。

| 角色 | 节拍 | 谁创建 | 职责 | 现状 |
| --- | --- | --- | --- | --- |
| **实时层** | 16 ms 窗 + 1 ms 填充 | 调用 `RealtimeLoop::run` 的那条 | 读不再更新的快照；取走动态位姿缓存和参考轨迹缓存的最新帧（参考轨迹即 nominal，由 MIR（MicroiRuckig，参考轨迹生成库）生成的期望轨迹）；`DetectCollision`；OSQP；Track 回退验证；填充；校验；ACK | 已接，独占整条路径 |
| **规划** | 50–200 ms | 本库 `std::thread` 或调用方 | 自己的 Scene clone；RRT（快速扩展随机树，一种采样规划方法）/ 路图；用缓存提交下一个路点 | 0.2.0 离线：`RrtPlanner`（Scene clone 上的 RRT-Connect）+ `walkViaChain` 逐个路点 `setGoal`；无线程、无缓存 |
| **动态障碍生产者** | 200 ms（0.1.0） | 调用方慢线程 | 生成 `DynamicObstacleFrame`；只写缓存，不碰 MORA | 0.1.0 已接：`submitDynamicObstacleFrame` |
| **监督** | 任意 | 调用方 | 日志、参数、停 | 部分在示例 |

实时层是唯一实时（RT）执行路径。CPU 绑核、`SCHED_FIFO`、`isolcpus` 只施加在这条线程上。规划和感知用普通优先级，可以分配内存。

0.1.0 动态障碍走**位姿缓存**：慢线程 `submitDynamicObstacleFrame` 只做校验和拷贝（不持有 MORA 环境）；实时层在窗首取走最新帧 → `SetTransform` → `resetHysteresis` → 照常查询。缓存只有一个槽位、只保留最新帧，生产过快时丢弃旧帧并计数（`dynamicObstacleDiagnostics`）。

```text
感知 ──快照指针──► 实时层 ──停滞标志──► 规划
                         ▲                 │
                         └──── 路点 / setGoal ──┘
```

### 3.1 实时层可以 / 不可以

| 可以 | 不可以 |
| --- | --- |
| 读固定不变的 `PlanEnvironment*` | `LoadFromFile` / 凸分解 / `Add` / `Remove` |
| 在这份快照上 `DetectCollision`、构造 CBF（控制屏障函数，衡量离碰撞还有多少安全余量的函数）安全约束、求解 QP（二次规划） | 调 MORA RRT / IK（逆运动学）重试循环 |
| `setCommandState` 写回段末解析状态 | 直接改规划线程的 Scene |
| Eigen / OpenMP = 1 线程 | 开 OSQP MKL、让查询自己并行 |

### 3.2 规划可以 / 不可以

| 可以 | 不可以 |
| --- | --- |
| `SceneLoader::clone` 出独立实例 B | 和实时层共用可变的那棵树 |
| 在 B 上做布尔碰撞、RRT、shortcut | 调用 `PositionMpc::compute` / `osqp_solve` |
| 往缓存写下一个关节路点 | 在实时层对象上 `setGoal` 而不经过缓存 |

`setGoal` 已经是「记下，下个窗口生效」，规划层只写缓存，实时层下个窗口读取。不要回调进 MORA 让它创建线程。

## 4. 缓存

跨线程只传只读数据。不要共享 `OsqpSolver`、`PositionMpc`、可变 `PlanEnvironment`。

| 缓存 | 写 | 读 | 内容 |
| --- | --- | --- | --- |
| 场景快照 | 感知 | 实时层（规划读自己的 clone，或只读同一个固定指针） | 固定不变的 `PlanEnvironment*`，双缓冲换指针，不要每窗深拷贝 |
| 下一个路点 | 规划 | 实时层 | 一个关节目标；到达后再提交下一个。不是时间轴上的参考轨迹 |
| 参考轨迹 | 慢线程 `NominalSource` | 实时层 | 一个参考窗口（`NominalWindow`），内容为 q/v/a/j + sequence / source time；只保留最新，`Track` 每窗取一次，过期或无法重新接续即 `Fallback` |
| 停滞 | 实时层 | 规划 | 残差不降 + 安全约束激活 / 松弛量（slack，允许安全约束被临时突破的惩罚项，正常应为 0）升高 + 速度已在可停车集合内（从当前状态出发，能在位置、速度、加速度限幅内停下来的状态集合），连续 $K$ 窗 |

### 4.1 0.1.0 的 200 ms 位姿缓存

0.1.0 暂不引入场景快照缓存。调用方慢线程默认每 200 ms 发布一份固定障碍集合的世界位姿，实时线程在窗首取到最新 sequence，并在自己的 `PlanEnvironment` 上应用 `SetTransform()`。MORA 环境仍然只由实时线程一个线程独占。

```text
调用方慢线程                   16 ms 实时线程
生成 pose frame ──控制缓存──► 取最新 → SetTransform → SCM（SGR 可停设定点调节 + CBF）
```

控制缓存固定容量、单生产者/单消费者、实时层不分配内存。新帧必须全量覆盖已注册动态障碍；整帧应用失败则回滚全部 pose，不能让查询看到半帧。MORA OSG 不接在线缓存：离线运行结束后，MIM（本库 MicroiMPC）将记录的命令和障碍快照组装为 `PathVisualizationTrack`，再由 Left/Right 手动点动。未来点云版本会把控制数据换成不可变的快照句柄（snapshot handle），但保留序号 / 时间 / 过期语义。

失败降级（保持 → 减速 → 告警）由规划或调用方做。实时层不自己更换绕行路线类别（同伦就是从障碍哪一侧绕过去这种离散选择）。见 [regulate.md](regulate.md) §11.1。

## 5. 求解器与隐式并行

| 库 | 这份构建 | 实时层策略 |
| --- | --- | --- |
| OSQP | `OSQP_ALGEBRA_BUILTIN` | 留在实时层调用栈。不要改链 MKL / CUDA |
| Eigen | 只定义了 `EIGEN_MPL2_ONLY` | 实时层入口 `Eigen::setNbThreads(1)`；需要的话加 `EIGEN_DONT_PARALLELIZE` |
| OpenMP（若被 MORA / FCL / Eigen 拉进来） | 未由本库打开 | 实时层入口 `omp_set_num_threads(1)` |
| MORA `DetectCollision` | 会分配；非线程安全 | 预分配工作区（MORA P1）；一份环境对一条线程 |

polish 是同线程一次额外分解，不是线程池。实机上关闭它是因为 `printf`，不是因为占用核心。

## 6. 需要 MORA 提供的保证

比「指定线程」小：

| 要 | 不要 |
| --- | --- |
| 一份 `PlanEnvironment` 只属于一个线程 | 在 `DetectCollision` / IK 里擅自开启 OpenMP / TBB |
| `ParallelClone` / 双缓冲给出**独立**实例 | 查询和 `Add`/`Remove` 争用同一棵树 |
| 并行度可以关闭（`setParallelism(0)` 或编译期单线程） | 调用方传入 `pthread_t` / 核号 |
| 读者快照是固定不变的指针 | 每窗 `Clone` 整棵树当作快照 |
| `ReplaceSource` 一次换完动态层 | `Remove`+`Add` 代替热更新 |

环境构建和凸分解允许分配内存，但必须在感知线程。实时层 16 ms 里只留查询的算术时间（完整查询约 0.7 ms / 位形）。清单见 [mora_todo.md](mora_todo.md) §4.2–4.5。

## 7. 本库要做的（未做）

不必先写通用线程池。先把约定写成代码：

1. 角色守卫：只有实时线程能进入 `computeStep` / `osqp_solve` / 快照上的 `DetectCollision`。

2. 实时层入口限制并行度：Eigen 用 1 线程；若链接了 OpenMP 也限制为 1。

3. 三个缓存（快照指针、路点、停滞），规划线程还没写也可以先留接口。

4. 规划线程由本库或调用方创建，进去先 clone 一份 Scene，再调 MORA。

5. ~~`CollisionQuery` 实时路径预分配行缓冲~~ 已做：候选、分组、选择与 sticky 都是按组预分配的临时缓冲，每窗不再分配。剩 MORA 侧 `DetectCollision` 的预分配工作区（[mora_todo.md](mora_todo.md) §4.5）。

`WorkspacePlanner` 仍是离线直线评测，不是这张表里的规划线程。`RrtPlanner` 是同一约定的离线版本：同求解器、同 Scene clone 隔离、路点链逐个提交给 `setGoal`，只是循环还在调用方（`walkViaChain`），缓存和线程留给下一版。

## 8. 不要做

| 不要 | 原因 |
| --- | --- |
| 让 MORA 调度 OSQP 或创建实时线程 | 节拍和 CPU 核心由本库管理 |
| 实时层和规划共用可变 `PlanEnvironment` | 不是线程安全的 |
| OSQP 改链 MKL 来「加快」16 ms 窗 | 隐式创建线程占用核心，尾延迟不可控 |
| 规划层产出时间轴参考 | 和 Regulate「只给目标」冲突 |
| 在 16 ms / 1 ms 上 `LoadFromFile`、分解、深拷贝环境 | 分配和锁会导致播放窗口超时 |
| 把查询移到规划线程再转发 $(h,\nabla h)$ | 多一次同步；先把实时层查询的内存分配去掉 |
