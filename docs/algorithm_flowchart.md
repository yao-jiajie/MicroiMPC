# 当前完整算法流程图：working_set8

MicroiMPC 是关节空间目标跟踪与局部避障库。下图对应当前已验证的独立
`--qp-profile working_set8` 配置：MIR Direct 参考、原生 HPIPM、机器人球模型与
环境 B 样条场、SHUA 自碰撞。原 `realtime.py` 和库默认配置是其他入口，不能把
本图的七路查询、有限内点及修正参数当成所有入口的默认值。

图一给出从启动到多目标结束的全链路，图二展开其中的原生 QP 子流程。
实线是控制及求解流程，虚线是计时外的离线验证。原始 MORA 几何审核不参与
该实验的在线候选接受决策；候选验收使用声明的球/场近似模型。

## 图一：启动、参考、几何、SCP、提交和多目标接续

```mermaid
flowchart TD
    A([开始]) --> B["加载关节目标序列、URDF 限幅和 MORA 静态场景<br/>加载 606 球模型、环境 B 样条场并校验绑定"]
    B --> C["配置 N=32、T=16 ms、预测时域 512 ms<br/>初始化七路查询池：六个后台线程加调用线程"]
    C --> D["仅初始化一次命令状态 q/v/a<br/>设置首目标，完成两次不提交的预热"]
    D --> E["进入下一控制周期<br/>读取已提交命令 x0 和最新目标快照"]

    E --> F["同步 MIR Direct 规划并验证解析参考<br/>生成与预测时域对齐的 N+1 个 q/v/a/j 状态"]
    F -- 参考生成或验证失败 --> FAIL
    F --> G{"当前状态、静态快照与净空合法？"}
    G -- 否 --> FAIL["本周期拒绝，已提交命令状态不变<br/>离线序列终止并记录原因"]
    G -- 是 --> H["上一周期 jerk 序列移位，尾部补零<br/>无可用热启动时使用零 jerk<br/>从 x0 解析滚动，得到初始预测锚点"]
    H --> I["沿预测轨迹更新 MORA 位姿和 Jacobian<br/>32 个末端点加 96 个段内点，共 128 个逻辑采样点"]
    I --> ENV["环境：对全部运动球查询 B 样条场<br/>每连杆选最近三条，加入需保留的拒绝见证<br/>每姿态最多 18 条环境硬行"]
    I --> SELF["自碰撞：SHUA 完整球对最小距离查询<br/>12 个启用连杆对各返回一条硬行"]
    ENV --> J["在当前锚点线性化净空<br/>构造结构化 OCP-QP：状态 q/v/a，输入 jerk<br/>保留动力学等式、限幅、信赖域和碰撞硬行"]
    SELF --> J

    J --> COUNT{"SCP 外层仍有次数？<br/>最多三次，恢复也计次"}
    COUNT -- 否 --> FAIL
    COUNT -- 是 --> Q["调用图二：原生 HPIPM QP 子流程<br/>工作集求解、完整硬行修正及必要的完整 QP 重解"]
    Q --> QOK{"返回通过物理和仿射检查的候选？"}
    QOK -- 否 --> REC{"错误可恢复，尚未冷恢复<br/>且仍有外层次数？"}
    REC -- 否 --> FAIL
    REC -- 是 --> COLD["进入一次冷启动可行性恢复模式<br/>使用完整原硬行；必要时采用恢复信赖域<br/>目标暂改为可行性投影，安全阈值不变"]
    COLD --> COUNT

    QOK -- 是 --> K["按候选 jerk 重新生成全部预测采样姿态<br/>重新查询全部球场与启用自碰撞组的最小净空<br/>常规验收无需构造 Jacobian 行"]
    K --> CLEAR{"完整非线性模型净空通过？"}
    CLEAR -- 否 --> BT{"首轮且初始锚点完全可行？"}
    BT -- 是 --> LS["最多三次半步回溯：1/2、1/4、1/8<br/>每次重新传播并检查原仿射行、物理限幅<br/>完整几何和 merit；只保留合格试探"]
    LS --> LSOK{"找到合格回溯候选？"}
    LSOK -- 是 --> ACCEPT
    LSOK -- 否 --> UPDATE
    BT -- 否 --> UPDATE

    CLEAR -- 是 --> MERIT{"merit 验收通过？<br/>或满足小步完全可行例外"}
    MERIT -- 是 --> ACCEPT["接受候选预测<br/>early_accept 开启，不强求非线性最优收敛"]
    MERIT -- 否 --> UPDATE["按拒绝原因更新 SCP<br/>保留违规环境球身份并在候选处重新线性化<br/>或恢复旧锚点、缩小信赖域"]
    UPDATE --> COUNT

    ACCEPT --> PREP["只提取首段恒定 jerk<br/>再次检查首段解析 q/v/a/jerk 与命令序列<br/>prepareStep 返回待提交结果"]
    PREP -- 失败 --> FAIL
    PREP -- 通过 --> COMMIT["离线 computeStep 调用 commitStep<br/>提交首个 16 ms 三次多项式的解析末态 q/v/a<br/>后续周期从这个末态接续"]
    COMMIT -. 计时外 .-> AUDIT["原 MORA 几何 1 ms 离线采样审核"]
    AUDIT -. 失败 .-> AUDITFAIL["审核失败，终止验证并报告<br/>不把已提交步骤描述为未提交回滚"]
    AUDIT -. 通过 .-> SETTLE{"位置、速度、加速度<br/>连续五周期满足停稳阈值？"}
    SETTLE -- 否 --> LIMIT{"该目标已达 450 周期上限？"}
    LIMIT -- 否 --> E
    LIMIT -- 是 --> STOP["终止：该目标未在周期上限内停稳"]
    SETTLE -- 是 --> MORE{"还有下一个目标？"}
    MORE -- 是 --> NEXT["切换下一关节目标<br/>保留原命令 q/v/a，不回到旧起点"]
    NEXT --> E
    MORE -- 否 --> DONE(["导出整条参考和实际轨迹、验证报告<br/>可选连续 3D 回放，结束"])
    DONE -. 验证工具另行执行 .-> EXT["对整条已提交轨迹<br/>独立复核连续三次多项式的物理限幅极值"]

    classDef reject fill:#fff1f0,stroke:#b42318,color:#7a271a;
    classDef accepted fill:#ecfdf3,stroke:#027a48,color:#054f31;
    classDef audit fill:#f4f3ff,stroke:#6941c6,color:#42307d;
    class FAIL,AUDITFAIL,STOP reject;
    class ACCEPT,COMMIT,DONE accepted;
    class AUDIT,EXT audit;
```

## 图二：工作集 HPIPM、有限修正、完整硬行验收与回退

```mermaid
flowchart TD
    Q0(["输入：x0、参考、锚点几何、信赖域和求解模式"]) --> Q1["保留全部原非冗余硬行清单<br/>剔除在动力学可达范围内必然满足的冗余行<br/>装配状态/输入上下界与线性动力学"]
    Q1 --> MODE{"是否为冷可行性恢复模式？"}
    MODE -- 是 --> FULL["使用全部原硬行<br/>恢复模式使用可行性投影目标"]
    MODE -- 否 --> SELECT["选 QP 初始行集<br/>当前接近行 + 二次目标无约束解提示行<br/>状态/jerk 硬界始终保留"]
    SELECT --> IPM
    FULL --> IPM["原生 HPIPM OCP-QP 内点求解<br/>每次原生调用最多八次迭代<br/>保留 32 步时序结构，不做部分凝聚"]

    IPM --> STATUS{"原生状态可用且数值有限？<br/>收敛，或达到迭代上限的有限提案"}
    STATUS -- 否 --> CANFULL{"当前仍是部分硬行集？"}
    CANFULL -- 是 --> CFULL["装入全部原硬行，冷初始化后重解<br/>保留本次跟踪或恢复模式的原目标"]
    CFULL --> IPM
    CANFULL -- 否 --> QFAIL(["向外层返回分类错误<br/>不提交命令"])

    STATUS -- 是 --> PROP["将 jerk 投影到原输入盒<br/>从 x0 重新解析传播全部 q/v/a<br/>扫描全部原硬行和状态/信赖域界"]
    PROP --> NEED{"存在需要修正的原硬约束违规？<br/>且当前模式允许有界修正"}
    NEED -- 是 --> POLISH["最多 32 次原 jerk 半空间修正<br/>部分行集且 H 正定时用原目标 Hessian 度量<br/>否则用欧氏方向；每次重传播和全行扫描"]
    POLISH --> SCAN
    NEED -- 否 --> SCAN{"全部原硬行和状态/信赖域界通过？"}
    SCAN -- 否 --> RETRY{"仍有合法的增行或完整 QP 回退？"}
    RETRY -- 是 --> RESTORE["失败修正恢复原生 jerk 提案<br/>加入违规行，或装入全部原硬行<br/>重新求解同一目标 QP"]
    RESTORE --> IPM
    RETRY -- 否 --> QFAIL

    SCAN -- 是 --> PHYSICAL["检查所有 32 段三次多项式的 q/v/a/jerk 极值<br/>复查末端与段内的原仿射碰撞净空"]
    PHYSICAL --> PHOK{"解析物理检查通过？"}
    PHOK -- 否 --> QFAIL
    PHOK -- 是 --> REPORT["输出候选 jerk 与全部预测状态<br/>保留原生状态和残差诊断<br/>截断或修正过的提案不宣称原问题最优收敛"]
    REPORT --> QOUT(["返回图一，继续完整非线性几何与 merit 验收"])
```

## 图中的关键含义

- **两层工作集不同**。几何提供器在每个姿态选择环境球见证，拒绝见证必须在预算
  内保留；QP 后端再从这些线性化硬行中选初始求解行集。候选几何验收仍覆盖
  全部球/启用自碰撞组，最终仿射检查也覆盖全部原非冗余硬行。
- **状态与输入**。原生 OCP-QP 显式保留 $x=[q,v,a]$ 与每段恒定 jerk 输入。
  $\dot q=v,\dot v=a,\dot a=j$ 的精确离散动力学连接各段；解析滚动用于构造
  锚点、输出和检查。仅在有界修正方向计算中消去状态，不把整个 QP 改为稠密问题。
- **当前目标和代价**。目标是关节目标，MIR Direct 每周期从已提交命令向目标重新
  生成参考；本例目标速度/加速度为零。QP 跟踪参考 q/v/a，直接 jerk 跟踪权重为零。
  跟踪代价按预测结点求和，不在每次求解中做连续时间数值积分。
- **几何参数**。环境净空全时域 30 mm，自碰撞 1 mm，场修正 0.1 mm。四个
  逻辑采样时刻为每段的 4/8/12/16 ms；32×4=128，完全相同姿态可合并查询。
  最小净空选择随姿态改变；场外、非有限、容量溢出和快照改变均拒绝。
  并行按姿态分工；环境与自碰撞分支表示两类必需结果，并非每个姿态再分别开线程。
  资产校验及几何查询异常也直接终止；只有分类允许的 QP 错误才尝试冷恢复。
- **merit 与信赖域**。merit 同时比较跟踪代价和几何/盒违规的变化；其违规惩罚
  只用于选择迭代，不能放宽执行硬行。完全可行且最大预测位置变化不超过
  $5\times10^{-4}$ rad 时，允许至多 $10^{-4}$ 的绝对代价增加。
  初始信赖域 0.1 rad，失败时按实际拒绝步长缩小；仅缩域时不必重查未变的锚点。
- **三种有界次数不能混为一谈**。最多三次 SCP 外层尝试；每次原生 QP 调用最多
  八次内点；每次允许的硬行修正最多 32 次。工作集增行/完整 QP 重解可增加原生
  调用次数，不能把“八次内点”写成整个控制周期只运行八次。
- **停稳与接续**。当前目标文件要求最大位置误差 ≤$10^{-4}$ rad、速度
  ≤$2\times10^{-4}$ rad/s、加速度 ≤$10^{-3}$ rad/s²，连续五周期后才切换目标。
  每个目标最多 450 周期；目标切换不重置命令状态。
- **离线与柜控区别**。当前独立示例没有打开机器人传输。离线 `computeStep()`
  在准备成功后立即提交；实际 `RealtimeLoop` 才会以 1 ms 解析采样发送首段，
  发送成功后提交，失败走发送路径的停止处理。图中没有把柜控发送计入已有离线数据。
- **可行性与收敛不同**。`early_accept` 使完整验收通过即可返回；有限迭代及修正
  提案可以被接受，但不构成最优收敛、连续碰撞或递归可行性证明。当前 `working_set8`
  未启用尾部修复、初始可行种子直接复用或额外几何修正投影；图二的 QP 硬行修正
  是另一个流程。未配置墙钟截止时，16 ms 是验证目标，不是强制拒绝截止时间。

## 源码对应

| 部分 | 当前实现 |
| --- | --- |
| 配置选择 | [`tools/run_optimized_sequence.py`](../tools/run_optimized_sequence.py)，`WORKING_SET_QP_PROFILE` |
| 多目标、预热、离线审核与停稳 | [`run_target_sequence.cpp`](../tools/environment_bspline/run_target_sequence.cpp)，`run()` |
| MIR 目标参考 | [`target_reference.cpp`](../src/reference/target_reference.cpp)，`TargetReferenceGenerator::reference()` |
| 准备与提交 | [`microi_mpc.cpp`](../src/runtime/microi_mpc.cpp)，`prepareStepWithBudget()` / `commitStep()` |
| 锚点、SCP、回溯、冷恢复、验收 | [`prediction_geometry.cpp`](../src/runtime/prediction_geometry.cpp)，`computePredictionGeometry()` |
| 球场及 SHUA 查询 | [`experimental_bspline_provider.cpp`](../tools/environment_bspline/experimental_bspline_provider.cpp)，`Impl::query()` / `queryBatch()` |
| 工作集、硬行修正、全 QP 重解 | [`hpipm_solver.cpp`](../src/mpc/hpipm_solver.cpp)，`solveImpl()` / `polishPrimal()` |
| 计时外独立连续限幅审核 | [`audit_command_limits.py`](../tools/audit_command_limits.py)，`audit_command_limits()` |

实现公式见[预测几何 §20.10](prediction_geometry.md#2010-工作集-qp-的完整硬行修正实验)，
模型边界见[球/场实验 §36](environment_bspline.md#36-工作集完整硬行修正与七路查询的-16-ms-离线结果2026-11-10)。
