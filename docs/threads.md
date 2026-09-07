# 线程角色与跨库边界

现在代码是单线程；规划 / 感知层还没有。MORA 也没有「指定线程做查询」的入口。今天不冲突，是因为还没第二条线程。加规划或感知之前，先把角色和邮箱钉死。换边见 [regulate.md](regulate.md) §11.1；MORA 缺口见 [mora_todo.md](mora_todo.md)。

**前提（默认已知，不需要实验验证）：局部梯度没有全局视野。** 快层角色（SCM）看穿障碍、规划绕行在构造上不可能——这是设计前提，不是待验证假设；全局到达只在专门设计的机制（规划线程的 RRT / 路图）里。本文的角色划分正是这一前提的工程表达：快层只做局部，绕行归规划层。

## 1. 现在在跑什么

`RealtimeLoop::run` 占整条热路径，都在**调用方那一条线程**上：

```text
DetectCollision → OSQP → 三次式填充 → 有限差分门禁 → send / waitAck
```

没有规划线程，没有核绑定，没有角色守卫。Regulate 每窗自己填设定点，同一条线程。

这份 OSQP 是 `OSQP_ALGEBRA_BUILTIN`（QDLDL），不是 MKL / CUDA。ADMM 和 polish 都在调用栈里，**不会自己拉工人**。柜上示例关掉 polish。所以当前不是「OSQP 线程 vs MORA 线程」。

MORA 不是线程安全的。`SetJointPosition` 改共享状态；并行必须每人一份 `Robot` + `PlanEnvironment`（`SceneLoader::clone`）。`ParallelClone` 是给规划工人复制实例，不是把一次查询派到某号核。

`CollisionQuery` 头文件还写着「最好在规划线程查，再把 $(h,\nabla h)$ 转给跟踪层」。和现在 `computeStep()` 里查是反的。在查询还分配的阶段，查留在快层、把分配砍掉，比再加一次跨线程转发更干净。

## 2. 真正会炸的三件事

加规划 / 感知层，或依赖库自己开池，才会和 OSQP 撞：

1. **对象不同步。** 快层和规划层共用同一棵 FCL 树，一边 `SetJointPosition` / `Add`，一边查距离，是撕内存，不是抢核。
2. **隐式线程池。** Eigen 若开了 OpenMP、MORA / FCL 若内部并行、以后有人把 OSQP 改链 MKL，会在本库不知道的时候占满核，把 16 ms 窗尾延迟打穿。本库只定了 `EIGEN_MPL2_ONLY`，没有 `EIGEN_DONT_PARALLELIZE`，快层入口也没有 `Eigen::setNbThreads(1)`。
3. **没有主人。** 谁可以调 MORA、谁可以 `setGoal`、快照指针谁换，都没写死。

不要让 MORA 提供「在这根 `pthread_t` 上跑 `DetectCollision`」。核绑定和优先级是本库 + 启动脚本的事。MORA 只保证：一份环境只属于一个线程，查询里不偷开工人。

## 3. 角色

线程由 **本库或调用方** 创建。MORA 不创建、不调度本库的线程。

| 角色 | 节拍 | 谁创建 | 职责 | 现状 |
| --- | --- | --- | --- | --- |
| **快层** | 16 ms 窗 + 1 ms 填充 | 调用 `RealtimeLoop::run` 的那条 | 读冻结快照；`DetectCollision`；OSQP；填充；门禁；ACK | 已接，独占整条路径 |
| **规划** | 50–200 ms | 本库 `std::thread` 或调用方 | 自己的 Scene clone；RRT / 路图；邮箱投下一个 via | 0.2.0 离线：`RrtPlanner`（Scene clone 上的 RRT-Connect）+ `walkViaChain` 逐 via `setGoal`；无线程、无邮箱 |
| **动态障碍生产者** | 200 ms（0.1.0） | 调用方慢线程 | 生成 `DynamicObstacleFrame`；只写邮箱，不碰 MORA | 0.1.0 已接：`submitDynamicObstacleFrame` |
| **监督** | 任意 | 调用方 | 日志、参数、停 | 部分在示例 |

快层是唯一 RT。绑核、`SCHED_FIFO`、`isolcpus` 只施加在这条线上。规划和感知用普通优先级，可以分配。

0.1.0 动态障碍走**位姿邮箱**：慢线程 `submitDynamicObstacleFrame` 只做校验和拷贝（不持有 MORA 环境）；快层在窗首 drain 最新帧 → `SetTransform` → `resetHysteresis` → 照常查询。邮箱单槽 latest-only，生产过快丢旧帧并计数（`dynamicObstacleDiagnostics`）。

```text
感知 ──快照指针──► 快层 ──停滞标志──► 规划
                      ▲                 │
                      └──── via / setGoal ──┘
```

### 3.1 快层可以 / 不可以

| 可以 | 不可以 |
| --- | --- |
| 读冻结 `PlanEnvironment*` | `LoadFromFile` / 凸分解 / `Add` / `Remove` |
| 在这份快照上 `DetectCollision`、拼 CBF、求 QP | 调 MORA RRT / IK 重试循环 |
| `setCommandState` 写回段末解析状态 | 直接改规划线程的 Scene |
| Eigen / OpenMP = 1 线程 | 开 OSQP MKL、让查询自己并行 |

### 3.2 规划可以 / 不可以

| 可以 | 不可以 |
| --- | --- |
| `SceneLoader::clone` 出独立实例 B | 和快层共用可变的那棵树 |
| 在 B 上做布尔碰撞、RRT、shortcut | 调用 `PositionMpc::compute` / `osqp_solve` |
| 往邮箱写下一个关节 via | 在快层对象上 `setGoal` 而不经邮箱 |

`setGoal` 已经是「记下，下窗生效」，规划层只写邮箱，快层下窗读。不要回调进 MORA 让它开线程。

## 4. 邮箱

跨线程只走只读信。不要共享 `OsqpSolver`、`PositionMpc`、可变 `PlanEnvironment`。

| 邮箱 | 写 | 读 | 内容 |
| --- | --- | --- | --- |
| 场景快照 | 感知 | 快层（规划读自己的 clone，或只读同一冻结指针） | 冻结 `PlanEnvironment*`，双缓冲换指针，不要每窗深拷贝 |
| 下一个 via | 规划 | 快层 | 一个关节目标；到了再投下一个。不是时间轴参考 |
| 停滞 | 快层 | 规划 | 残差不降 + 屏障激活 / slack 抬头 + 速度已在可停盒，连续 $K$ 窗 |

### 4.1 0.1.0 的 200 ms 位姿邮箱

0.1.0 暂不引入场景快照邮箱。调用方慢线程默认每 200 ms 发布一份固定障碍集合的世界位姿，快线程在窗首 drain 到最新 sequence，并在自己的 `PlanEnvironment` 上应用 `SetTransform()`。MORA 环境仍只有快线程一个主人。

```text
调用方慢线程                   16 ms 快线程
生成 pose frame ──控制 mailbox──► drain latest → SetTransform → SCM
```

控制邮箱固定容量、单生产者/单消费者、快层不分配。新帧必须全量覆盖已注册动态障碍；整帧应用失败则回滚全部 pose，不能让查询看到半帧。MORA OSG 不接在线邮箱：离线运行结束后，MIM 将记录的命令和障碍快照组装为 `PathVisualizationTrack`，再由 Left/Right 手动点动。未来点云版本会把控制 payload 换成不可变 snapshot handle，但保留 sequence/time/stale 语义。

失败降级（保持 → 减速 → 告警）由规划或调用方做。快层不自己换同伦。见 [regulate.md](regulate.md) §11.1。

## 5. 求解器与隐式并行

| 库 | 这份构建 | 快层策略 |
| --- | --- | --- |
| OSQP | `OSQP_ALGEBRA_BUILTIN` | 留在快层调用栈。不要改链 MKL / CUDA |
| Eigen | 只定了 MPL-2 | 快层入口 `Eigen::setNbThreads(1)`；需要的话加 `EIGEN_DONT_PARALLELIZE` |
| OpenMP（若被 MORA / FCL / Eigen 拉进来） | 未由本库打开 | 快层入口 `omp_set_num_threads(1)` |
| MORA `DetectCollision` | 会分配；非线程安全 | 预分配工作区（MORA P1）；一份环境对一条线程 |

polish 是同线程一次额外分解，不是工人池。柜上关它是因为 `printf`，不是因为抢核。

## 6. 向 MORA 要的合同

比「指定线程」小：

| 要 | 不要 |
| --- | --- |
| 一份 `PlanEnvironment` 只属于一个线程 | 在 `DetectCollision` / IK 里偷开 OpenMP / TBB |
| `ParallelClone` / 双缓冲给出**独立**实例 | 查询和 `Add`/`Remove` 抢同一棵树 |
| 并行度可关（`setParallelism(0)` 或编译期单线程） | 调用方传入 `pthread_t` / 核号 |
| 读者快照是冻结指针 | 每窗 `Clone` 整棵树冒充快照 |
| `ReplaceSource` 一次换完动态层 | `Remove`+`Add` 冒充热更新 |

环境构建和凸分解允许分配，但必须在感知线程。快层 16 ms 里只留查询的算术时间（完整查询约 0.7 ms / 位形）。清单见 [mora_todo.md](mora_todo.md) §4.2–4.5。

## 7. 本库要做的（未做）

不必先写通用线程池。先把契约变成代码：

1. 角色守卫：只有快层线程能进 `computeStep` / `osqp_solve` / 快照上的 `DetectCollision`。
2. 快层入口锁并行：Eigen 1 线程；若链了 OpenMP 也锁成 1。
3. 三只邮箱（快照指针、via、停滞），规划线程还没写也可以先留接口。
4. 规划线程由本库或调用方创建，进去先 clone 一份 Scene，再调 MORA。
5. ~~`CollisionQuery` 热路径预分配行缓冲~~ 已做：候选、分组、选择与 sticky 都是按组预分配的 scratch，每窗不再分配。剩 MORA 侧 `DetectCollision` 的预分配工作区（[mora_todo.md](mora_todo.md) §4.5）。

`WorkspacePlanner` 仍是离线直线评测，不是这张表里的规划线程。`RrtPlanner` 是同一契约的离线先行：同求解器、同 Scene clone 隔离、路点链逐 via 投给 `setGoal`，只是循环还在调用方（`walkViaChain`），邮箱和线程留给下一版。

## 8. 不要做

| 不要 | 原因 |
| --- | --- |
| 让 MORA 调度 OSQP 或创建快层线程 | 节拍和核是本库的 |
| 快层和规划共用可变 `PlanEnvironment` | 不是线程安全的 |
| OSQP 改链 MKL 来「加快」16 ms 窗 | 隐式工人抢核，尾延迟不可控 |
| 规划层产出时间轴参考 | 和 Regulate「只给目标」冲突 |
| 在 16 ms / 1 ms 上 `LoadFromFile`、分解、深拷贝环境 | 分配和锁会打穿播放窗 |
| 把查询搬到规划线程再转发 $(h,\nabla h)$ | 多一次同步；先把快层查询的分配砍掉 |
