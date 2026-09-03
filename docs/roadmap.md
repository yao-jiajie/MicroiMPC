# 实现路线

现在代码在跑什么、下一步做什么。算法细节不在这里，见 [regulate.md](regulate.md)；MORA 侧缺口明细见 [mora_todo.md](mora_todo.md)。

## 1. 现在在跑什么

引导只有 SGR（可停目标镇定，代码 `Regulate`）：`setGoal(q)` 之后，每个播放窗把目标投到 jerk 可停集合上，QP 求该窗常 jerk，柜上按 1 ms 求值发送。CBF 打开时同一套 QP 加屏障行，此时即 SCM。场景由 `loadScene` 一次装载；已注册、固定形状的动态障碍可在窗首更新世界位姿。没有 IK 入口，也没有动态拓扑替换或点云凸分解。

GBT 轨迹固定 **1 ms**。QP 不在 1 ms 线上逐点求：默认一包 16 点，窗周期 **16 ms**，预测步 $N=16$（前瞻 256 ms）。16×16 默认配方实测 QP 约 3.3 ms mean、6.5 ms peak，窗内留出填充、门禁和 ACK 记账时间。

## 2. 已落地 / 未落地

| 已落地 | 未落地（产品需要） |
| --- | --- |
| 窗口常 jerk QP + OSQP | `setCartesianGoal` / MORA IK 入口 |
| SGR + jerk-aware 可停集合 | 场景动态凸块替换 |
| 跟踪层 CBF | 点云 → 在线凸分解（在 MORA） |
| `WorkspacePlanner`（直线或拒绝） | 换边 / 重规划（规划层） |
| `AgilebotRealtimeClient` / `RealtimeLoop` | 真机闭环验收（延迟标定已随 TRACE 交付，见 §4） |
| 最多 4 个固定形状动态障碍的位姿邮箱 | 点云动态层 / 凸块增删 / 环境快照 |
| Python 绑定（配置 + 调 C++ 环） | |

## 3. 模块现状

| 模块 | 路径 | 现状 |
| --- | --- | --- |
| `StateEstimator` | `estimation/` | command 历史；`setCommandState` 写回段末 $(q,v,a)$ |
| `regulateSetpoint` | `reference/` | jerk 可停区间；反向速度时锁在当前 $q$ |
| `mirPlan` / `mirPlanStates` | `reference/` | MIR `plan(path)`；着陆段用原生 v/a/jerk |
| `PositionMpc` | `mpc/` | 决策量 = 每窗常 jerk $w_k$；出解钳回 jerk 盒 |
| `SafetyLimiter` | `safety/` | 四盒求交一次夹（位置 > 速度 > 加速度 > jerk） |
| `CollisionQuery` | `collision/` | 穷举最近对 → $(h,\nabla_q h)$ |
| `MicroiMPC` | `runtime/` | 只有 SGR；开 CBF（SCM）必须先 `loadScene` |
| `RealtimeLoop` | `runtime/` | 16×1 ms、ACK、门禁、看门狗 |
| `WorkspacePlanner` | `planner/` | 离线直线；穿障失败 |
| 动态障碍 | `collision/` + `runtime/` | 最多 4 个预注册刚体；latest-only 位姿全量帧 |
| IK / 动态拓扑 / 点云 | — | 无 |

MORA 与 MIR 是硬依赖：MIR 只生成参考轨迹（着陆、离线时间参数化、对照基准），不进每窗 QP，见 [product.md](product.md) §7。运行期是否用 CBF 由 `CbfConfig::enabled` 决定。

## 4. 上柜要点

- 默认 TCP :5604；UDP :5605 可选；`use_rpc` 才拨 NNG :5600。
- batch 要 seq 0 握手。`startup_hold_segments` 先灌静止包。
- 上柜必须带 `--start` / `START`（没有默认 `getJointsFeedBack`）。
- 发前门禁：1 ms 有限差分限幅（`limit_margin` 默认 1.05）。
- `segment_wall_budget_s` 只算除 ACK 以外的活；`ack_timeout_s` 不要短于一窗。
- 上机顺序：`--hold` → `--replay-deg`（无 QP）→ 空旷 `--delta-deg` → 再 `--cbf`。四步验收的完整说明在 [protocol_agilebot_realtime.md](protocol_agilebot_realtime.md) §6。
- `TRACE` 已有每包 slack / h / 限幅比 / 求解耗时、真最小间隙与对标识（`min_clearance_m` / `closest_pair`）、对向（`opposing_rows`）、停滞（`stalled`）与未收敛计数（`unconverged_steps`；`max_consecutive_unconverged > 0` 时连续未收敛升格为安全事件停发）。`result.servo_delay_s` 给出 command→servo 延迟（交叉相关），标到 `CbfConfig.brake_delay_s` 后制动裕度才定量成立。光滑值若做了，必须和真距离对照。

## 5. 怎么跑

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

| 入口 | 内容 |
| --- | --- |
| `microi_mpc_direct_p2p_cbf` | 直连 P2P + CBF |
| `python example/python/regulate_realtime.py` | 预演 `scene_viz` 后按 `CONTROLLER_IP` 上柜 |
| `microi_mpc_regulate_realtime --dry-run` / `--ip` | C++ 发送环 |
| `python example/python/teach_pendant.py` | MORA 示教器记关节 |

## 6. 路线

今天的形态是快层闭环（SCM：SGR + CBF + 发送环），并能读取预注册固定形状障碍的位姿帧。接上完整产品仍差三块：**动态拓扑/点云环境、笛卡尔目标、换边**。前两块卡在 MORA 接口，明细见 [mora_todo.md](mora_todo.md)，顺序如下：

```text
① 点云 → 多凸块（MORA，C++）     先离线 PLY 打通「分解 → 距离查询」
② ReplaceSource + 读者快照（MORA）静态 CAD 仍在，相机层可热替换
③ 少分配的 DetectCollision（MORA）给 16 ms 窗留出算术时间
④ 本库 CollisionQuery 改读快照     CBF 公式不动
⑤ 本库 setCartesianGoal           调现有 C12A IK，只包一层，不重写 IK
⑥ 规划层 / 换边                    线程、邮箱、停滞触发（threads.md）
⑦ 延迟标定 + 真机闭环验收          按 protocol 的四步验收
```

⑤ 不依赖 ①–④；⑥ 需要 ④ 的动态快照与停滞诊断；⑦ 贯穿始终。感知线程与快层的角色边界在 [threads.md](threads.md)。

顺滑（快速抖动）的根因与分期路线见 [survey.md](survey.md) §8：短期修求解器截断与窗间 jerk 连续性，中期名义轨迹 + QP 安全滤波分层，长期 HOCBF / 终端约束。不改变 ①–⑦ 的排期，短期项可穿插进行。

被明确排除的东西：把预测时域拉到秒级、在快层注入切向偏置、把 OcTree / ESDF 当快层几何、在本库实现凸分解或第二份场景图。理由分别见 [regulate.md](regulate.md) §11.1、[survey.md](survey.md) §4。

## 7. 0.1.0：200 ms 慢层动态环境

### 7.1 版本目标

0.1.0 先不接点云，也不做环境快照系统。第一版只处理**启动时已经注册、形状和数量固定、运行中只改变世界位姿**的动态障碍：调用方慢线程默认每 200 ms 产生一帧障碍位姿，MicroiMPC 的 16 ms 快线程在窗首应用最新帧，再用现有 SCM 重解 QP。

**已落地（0.1.0 主干）**：`dynamic_obstacles.h`（数据合同 + SPSC latest-only 邮箱 + 全量校验 + 诊断）、SceneLoader 动态设备打包成一个 `ObjectGroup`（`SceneLoaderOptions::dynamic_device_ids`）、`CollisionQuery::applyDynamicFrame`、`MicroiMPC::submitDynamicObstacleFrame` + 窗首 drain/应用/resetHysteresis、Python 绑定、单测 + 真实场景闭环测试（设备搬到腕部 → h 变差，搬远 → 恢复）、`tools/probe_dynamic_frames`（帧流发生器）与 scene_viz `--dynamic` 点动。`dynamic_obstacle_cbf.py` 以控制时间确定性地产生 box/sphere 帧，运行真实 SCM，记录实际发送命令；scene_viz 把实际命令和障碍快照组装成 MORA `PathVisualizationTrack`，只用 MORA 左/右键原子逐帧更新机械臂和障碍，不提供 Live 流或自动播放。

这里的“避障”仍是 SCM：障碍挡住目标方向时减速、停住并上报；障碍移开后继续朝原关节目标运动。不做 RRT、换边或自动绕行。

```text
程序生成的障碍轨迹（默认 5 Hz，可配置）
    │
    ▼
调用方慢线程：生成 DynamicObstacleFrame
    │  SPSC latest-only mailbox；不调用 MORA
    ▼
16 ms 快线程：窗首取最新帧 → SetTransform → reset hysteresis
    │
    ▼
MORA DetectCollision（自动刷新 broadphase）→ CBF → SCM → 16×1 ms
```

### 7.2 为什么先做位姿邮箱

MORA 的 `ObjectsBase::SetTransform()` 已经更新 FCL transform 和 AABB；下一次 `DetectCollision()` 会先执行 `CollisionChecker::Update()`，因此移动已有障碍不需要改 MORA。真正的并发约束是 MORA 环境非线程安全：慢线程不能一边 `SetTransform`，快线程一边查询。

0.1.0 采用**位姿邮箱 + 快线程应用**：

- 慢线程只写普通数据，不持有或修改 `PlanEnvironment`。
- 快线程独占 MORA 环境，只在一个 16 ms 窗开始时应用完整帧，然后查询。
- 不需要 clone、双环境或原子环境快照；新增成本只发生在有新版本的窗。
- 接口按“版本化环境更新”设计，不把 MORA `SetTransform` 暴露给调用方。未来点云后端可把同一消费语义换成不可变快照，而不改变 SCM。

这条路线只适合固定形状/数量的障碍。点云分解会改变凸块数量和拓扑，仍留给后续版本的快照后端。

### 7.3 数据合同

```cpp
struct DynamicObstaclePose {
 ObstacleId id;
 mora::SE3 tf_world_obstacle;
};

struct DynamicObstacleFrame {
 std::uint64_t sequence;
 SteadyTime source_time;
 std::array<DynamicObstaclePose, kMaxDynamicObstacles> poses;
 std::size_t size;
};
```

- 障碍在启动冷路径注册，ID 稳定且映射到 MORA 已有对象；运行中不增删、不改形状。
- 每帧必须包含全部已注册动态障碍且每个 ID 恰好一次。未知、重复、缺失 ID，非有限位姿，倒退的 sequence/time 都拒绝。
- 第一版 `kMaxDynamicObstacles >= 4`，禁止快层动态分配。
- 邮箱为单生产者/单消费者有界队列；快线程一次 drain，应用 sequence 最大的一帧。生产过快时丢旧帧并计数，不积压历史环境。
- `source_time` 使用单调时钟；诊断分别记录 frame age、sequence、应用时间、丢帧数和拒绝原因。

建议的公开边界是 `submitDynamicObstacleFrame(frame)`；它只复制和校验普通数据，不直接改环境。内部环境应用接口保持私有，为未来 snapshot handle 留出替换点。

### 7.4 调度与安全语义

| 项 | 0.1.0 约定 |
| --- | --- |
| 慢层周期 | 默认 200 ms，可配置；测试 50/100/200/500 ms |
| stale 阈值 | 默认 600 ms，即连续约 3 个默认更新周期没有新帧 |
| stale 动作 | 不再朝目标前进，进入可停/保持并上报；新鲜帧恢复后可继续原目标 |
| 障碍速度 | 每个障碍配置 `max_speed_m_s`，超出相邻帧位移上限则拒绝该帧并停 |
| 帧间余量 | 动态 pair 使用 $d_{dynamic}=v_{obs,max}(t_{age}+T_{window}+t_{brake})$ 追加到安全距离 |
| 同窗一致性 | 每窗最多应用一帧；该窗全部 CBF 行使用同一 sequence |
| hysteresis | 应用新帧后清空 witness hysteresis，避免旧见证对粘到新障碍位姿 |
| 无更新窗 | 不调用 `SetTransform`，直接复用当前环境 |

帧间余量只加到包含动态障碍的 pair，不能抬高所有静态 CAD 行。若余量已使目标方向不可行，正确结果是停，不是购买大 slack。`max_slack > 1 mm` 仍拒绝在线发送。

### 7.5 分期实现

#### M0：MORA 能力探针

- 在独立测试中注册一个 box，循环 `SetTransform` 后调用 `DetectCollision`，验证距离、见证点和法向随位姿变化。
- 验证 1 个与 4 个障碍的 `SetTransform + DetectCollision` p50/p95/p99；目标是加上现有 QP/fill/gate 后仍小于 16 ms。
- 验证对象 ID 到 MORA 对象的稳定映射，以及 unknown/missing object 的失败行为。

#### M1：固定障碍注册与位姿邮箱

- 冷路径注册 `DynamicObstacleSpec{id, mora_object_name, max_speed_m_s}`；只引用 MORA 环境已有对象，不维护第二份几何。
- 实现固定容量 SPSC mailbox、sequence/time 校验、latest-only drain 和 dropped/rejected 计数。
- 先用程序生成的单移动箱体：远离 → 靠近 → 完全阻挡 → 静止 → 移开。

#### M2：SCM 窗首应用

- 在 `computeStep()` 的碰撞查询前调用一次 `applyLatestDynamicFrame()`。
- 只由快线程执行 MORA `SetTransform`；应用完整帧成功后才更新 active sequence。
- 一帧部分失败时不保留半更新环境：应用前保存旧 pose，失败则全部回滚并进入保持。
- 对动态 pair 加帧间运动余量；增加 stale/速度上限/版本诊断。

#### M3：状态机与恢复

- 状态为 `Fresh`、`StaleStopping`、`StaleHeld`、`FrameRejected`。
- `Fresh → StaleStopping` 后只允许 jerk/acc/vel 连续地刹停；不能直接重复当前位置造成命令导数跳变。
- 新鲜合法帧到达后重新评估 CBF；安全且 slack 未越线时恢复原目标，否则继续保持。
- 障碍完全挡路与 stale 必须区分诊断，方便未来点云链定位是“真的挡住”还是“环境没更新”。

#### M4：MORA `traj show` 动态障碍（indexed track 已落地）

- MORA `PathVisualizationConfig::SetTracks` 接收每个路径点的机器人关节与完整动态对象快照；该接口只依赖 MORA 自己的 `PathVisualizationTrack` 类型，不依赖 MicroiMPC。
- `PathVisualizationBuilder::LoadEnvironment()` 在创建 OSG 环境节点时保存 `object_name → osg::MatrixTransform` 映射。固定障碍集合在 viewer 启动时建图，运行中不重建 mesh。
- `PathTrackingHandler::Seek` 先应用 indexed object snapshot，再提交机器人索引；任一对象更新失败时整次切换拒绝。
- MORA 只支持 Left/Right 点动当前 track、Up/Down 切换 track；不提供 Live buffer、后台 producer、stale HUD、播放时钟或自动播放。
- `traj show` 不读取 SCM 快线程正在修改的 `PlanEnvironment`。MIM 先完成控制并记录同源命令/障碍帧，再构造完整 indexed track；可视化不反向参与安全决策。
- 保持旧 `ShowPath` / `ShowPaths` 调用兼容：没有动态帧来源时行为、键盘控制和碰撞调试与现在相同。
- 每个 sample 必须包含相同完整对象集合；未知/重复对象名或非法 SE3 在 viewer 启动前拒绝，不在运行中增删 OSG 节点。

#### M5：1/4 障碍集成与压力测试

- 单障碍做功能验收；4 障碍做 CBF 行切换、soft-min、opposing 和实时预算压力验收。
- 慢层周期扫 50/100/200/500 ms，障碍速度扫到声明上限；记录最小真实间隙、slack、未收敛、stale 次数与 work p50/p95/p99。
- 失败注入：丢帧、重复 sequence、时间倒退、NaN pose、未知/缺失 ID、超速和生产线程退出。

### 7.6 MORA `traj show` 现状与改造方案

MORA 的碰撞环境和 `traj show` 可视化能力要分开看：

- **碰撞支持动态位姿**：已有 `SetTransform` 和查询前 broadphase `Update()`。
- **indexed track 已支持**：MORA viewer 保存直接命名对象对应的 transform node，`Seek(index)` 原子应用同索引的机器人关节与障碍快照；MIM 不再自建或直接移动可视节点。
- **`ObjectGroup` 仍有缺口**：当前 MORA `LoadObjectsTracked` 展开组内几何时不登记组节点，不能用组名驱动整组可视变换。MIM 合成 box/sphere 在 viewer 中注册为同名直接对象；复杂动态设备组要等 MORA 提供组级 tracked node。
- **无在线显示**：MORA 已删除 Live frame/buffer/update callback；OSG 只显示 viewer 启动前构造好的 indexed samples，不与 MIM 控制线程并行。
- **Viser 只作辅助对照**：它已有 `RenderedObject.update_pose()`，可复用相同帧做 Web 展示，但不能替代 0.1.0 对 OSG `traj show` 的交付。

### 7.7 验收标准

| 场景 | 通过条件 |
| --- | --- |
| 静止动态障碍 | 与同位姿静态障碍的 $h$、见证点、法向和 SCM 命令在容差内一致 |
| 单障碍靠近 | sequence 单调，动态余量随 frame age 增长，SCM 连续减速且不穿障 |
| 完全阻挡 | 可停并保持，上报 blocked；不生成切向偏置或隐式 via |
| 障碍移开 | 保留原目标，合法新帧到达后自动恢复 |
| 600 ms stale | 连续刹停到保持，上报 stale；不拿过期位姿继续前进 |
| 坏帧/超速帧 | 整帧拒绝、环境不半更新、进入安全状态并报告原因 |
| 4 障碍压力 | 无数据竞争、无堆增长；`computeStep + fill + gate` p99 小于 16 ms |
| MORA `traj show` | 机器人轨迹和 1/4 个动态障碍同屏；HUD sequence/age 与控制日志一致，旧静态调用不回归 |
| 控制/显示一致性 | 控制与 viewer 使用相同源 frame sequence；两边可跳帧，但不拼接半帧，也不共享可变环境 |

### 7.8 明确不进 0.1.0

- 点云 IO、滤波、分割、凸分解、动态凸块增删或变形。
- MORA 不可变环境快照、`ReplaceSource` 或双环境交换。
- `traj show` 运行中新增/删除对象或替换 mesh；0.1.0 只更新启动时已有对象的位姿。
- RRT、路图、homotopy、自动换边和笛卡尔目标入口。

后续点云版本复用 `DynamicObstacleFrame` 的 sequence/time/stale/诊断语义，但把“固定对象位姿数组”替换为 MORA 发布的不可变环境 snapshot handle。届时慢线程构建完整环境，快线程只原子切换句柄，不再逐对象 `SetTransform`。
