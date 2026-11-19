# 优化配置的实机发送准备：虚拟障碍实验

2026-11-17 已确认当前实物为 C12B，下面的 C12A 球体/场资产尚不能用于该设备。
请先使用 [C12B 只读预检入口](c12b_hardware_adaptation.md)。实际发送准备现在还会
通过 `controller_web_origin` 读取硬件型号及限幅，型号混用在轨迹连接前拒绝。

可选关节反馈闭环见[设计方案](feedback_closed_loop_plan.md)：仍从队尾命令连续接续，
实际反馈经时间对齐和固定前缀预测后参与增广 MPC。本轮合成模型矩阵已完成，完整
目标链与全工况 16 ms 验收未通过，入口仍限本机模拟柜。单独的 `use_feedback` 仍
不会修正 MPC 预测，需要显式闭环模式；16 ms 预算保持。

本入口用于让真实机械臂执行关节轨迹，障碍约束来自软件中的静态虚拟场景。
当前周边没有对应的真实机床或障碍物，因此场景中的净空指标描述虚拟模型，
不能用于宣称通过了真实障碍避让验证。当前机器人模型与传输组合为裸臂 JBT C12A、
Agilebot 实时轨迹协议；其他机器人或工具模型需要相应适配和重新验证。

`run_optimized_realtime` 复用 `RealtimeLoop`，并与离线 `run_target_sequence`
共同使用 `target_sequence_config.h`。显式选择 `working_set8`：N=32、512 ms，
MIR 同步参考、信赖域序列凸规划（SCP）、原生 HPIPM 结构化最优控制二次规划
（OCP-QP）及原有完整候选验收。默认保留七路几何查询；显式
`--profile low-latency` 接入四路查询、QP检查点、RR1和进程内有界驻留，
支持recording、mock及Agilebot会话。后者的实机连接尚未验证。

## 1. 执行链路

```mermaid
flowchart LR
    A[显式命令起点与目标] --> B[模型哈希校验与场加载]
    B --> C[不提交的完整预热]
    C --> D[启动状态与会话校验]
    D --> E[prepareStepWithBudget 非ACK工作预算16 ms]
    E --> F[16个1 ms解析状态及独立限幅检查]
    F --> G[C++ TCP发送及ACK]
    G --> H[commitStep提交同一三次轨迹端状态]
    H --> I[停稳检查及调用方切换目标]
    I --> E
    E -->|失败或超时| S[二类停止并报告]
    F -->|拒绝| S
    G -->|丢失或错误ACK| S
```

中间目标满足 q/v/a 停稳条件连续五周期后，调用方在 ACK、commit 之后发布下一目标。
整条序列保持同一个连接、包序号及时间轴，只在最终目标停稳时置 `last_fragment`。
终包按协议不等待 ACK，并使用现有排空逻辑等待播放完成。ACK 表示入队，不表示机械臂
已跟踪到相应位置；默认关闭反馈控制时，仍只以已提交命令构建 MPC 状态。

## 2. 构建与无网络运行

已有本地 SDK、HPIPM 和参考距离查询项目时，在仓库根目录执行：

```bash
bash tools/build_optimized_realtime.sh

# 仅验证资产、配置和初始预测；不打开TCP。
bash build-deps/run_microimpc.sh python3 tools/run_optimized_realtime.py \
  --session tests/fixtures/virtual_realtime_session.json \
  --output-dir build-deps/optimized-realtime/smoke --validate-only

# 同一C++发送环连接内存录制传输；不连接机器人。
bash build-deps/run_microimpc.sh python3 tools/run_optimized_realtime.py \
  --session tests/fixtures/virtual_realtime_session.json \
  --output-dir build-deps/optimized-realtime/recording
```

测试夹具中的固定姿态只用于离线/模拟测试。发送入口没有默认 `START` 或默认 17 目标，
不会从基准轨迹文件自动选择真实机器人的起点。

构建位于独立的 `build-deps/optimized-realtime/`，不覆盖此前性能实验前缀。
`build_identity.json` 核对产品源码、公开头文件、产品二进制、原生适配器源码及二进制；
若源码或依赖前缀不匹配，启动器要求重建。修改发送环 ABI 后必须一起重建产品、
Python 绑定与独立驱动。原冻结二进制仍只对应其历史源码与实验报告。

可用 `bash tools/build_optimized_realtime.sh BUILD_DIRECTORY` 选择新的独立构建目录，
启动和测试时分别传 `--build-dir BUILD_DIRECTORY`，以保留历史性能前缀。
公共启动器为原生子进程显式设置OMP/OPENBLAS/MKL数值线程数为1，与离线基准一致；
这不控制自建几何查询池或MIR SDK线程池，报告另存传入的数值线程设置。
默认仍为七路几何查询。`--query-workers 1..8` 可在recording/本机回环中显式比较并行度，
最后一路由调用线程参与；全部构型及碰撞覆盖不变。默认实机配置保留七路，
只有第8节的完整低延迟配置允许四路，其他并行度在连接前拒绝。
`--query-hedge-us 50..5000` 显式选择拥有批次输入/输出的延迟补查实验，默认0。
每个构型仍有一份完整结果，延迟冗余副本独立持有旧批次，不访问已经交付的行向量。
详细统计/析构等待剩余副本，额外查询和后台工作单列；这没有实时调度保证，也尚未
取得采用所需的完整时限结果。实机入口会在连接前拒绝非零补查配置。
`--query-realtime` 在mock会话或显式低延迟配置中请求自身调用方/几何线程的SCHED_RR优先级1，
依赖本机已安装且授权的RealtimeKit。设置有限RTTIME，启动时申请，离线原几何审核前
恢复，记录每线程实际策略与恢复结果；默认关闭。基线配置的recording和实机会话
仍拒绝单独开启RR1。单独开启此选项仍有完整任务超时记录，不能声称满足16 ms。
`--validate-only`不申请实时调度，也不启动驻留线程。
`--compact-self-keys` 仅压缩固定SHUA有序连杆对的字符串标识，默认关闭；配对、
距离与梯度计算保持原含义。具体数据见当前加速实验。
`--qp-max-iterations 7` 与 `--qp-repair-iterations 32|64|96|128` 用于虚拟会话的
有界QP修正实验；默认仍为8次内点迭代、32次修正。`--capped-hessian-repair` 显式
让普通有限迭代跟踪提案也使用原目标Hessian度量，默认关闭。全部原硬行、解析物理
限幅和完整候选验收仍决定接受；实机入口拒绝这些配置偏离。不能仅凭迭代数更小
宣称完整周期更快，见[预测几何 §25](prediction_geometry.md#25-有限迭代提案的原目标度量修正2026-11-11进行中)。
`--full-candidate-rows` 在每次候选查询时生成梯度；`--candidate-rows-below-mm 0..30`
只在新鲜完整批次净空裕度较小时采用这种方式。默认仍为按需补梯度。复用当前候选
已有完整行可以避免部分补查，距离见证不足时仍刷新。这两个选项仅限虚拟会话；
阈值不是安全距离，也不减少预测样本。见[预测几何 §26](prediction_geometry.md#26-同构型新鲜候选行复用2026-11-12)。
`--geometry-backoff-mm 0..1` 只给QP仿射碰撞行增加内部净空余量，默认0；原始几何
净空和完整候选验收阈值不变。余量不可达时仍拒绝，限虚拟会话，见[预测几何 §27](prediction_geometry.md#27-仅qp仿射行的微小净空收紧2026-11-12实验中)。
`--qp-primal-check-after K` 在原内点上限之前检查完整原始可行性及相对热启动的
原目标不增条件，默认0关闭；未通过时接续同QP剩余迭代，原精度和完整输出门控
保持。默认实机配置拒绝非零检查点；显式低延迟配置只允许固定第4次检查点。
`--geometry-projection-iterations 16|32|64|128` 可启用既有有界几何修正，默认0；
失败仍尝试完整QP，不能仅凭较少QP调用宣称最大耗时达标。见[预测几何 §28](prediction_geometry.md#28-原始可行性与代价下降检查点2026-11-12独立虚拟组)。
本轮的 `--column-repair-scan`、`--self-motion-certificate`、
`--environment-motion-certificate` 均为默认关闭的显式实验。后两项只改变候选正净空
的查询实现，成行梯度、物理硬界、完整覆盖及预算拒绝规则保留。阶段收益和已发生的
发送环超时见[当前加速验证](virtual_latency_acceleration.md)，不将离线通过直接当作实机依据。

`tools/test_optimized_realtime.py` 校验构建身份并显式加载这一前缀中的Python绑定，
避免已有editable安装把导入重定向到旧模块。绑定回归可使用第4节相同的动态库路径，
执行 `python3 tools/test_optimized_realtime.py -q`。

## 3. 会话输入与后续连接方式

复制 `config/virtual_realtime_session.json.example` 到
`config/virtual_realtime.local.json`，填入实际数据。配置使用 SI 单位：关节 rad、速度
rad/s、加速度 rad/s²。关键字段如下。

| 字段 | 含义 |
| --- | --- |
| `environment_mode: virtual` | 障碍物只存在于虚拟场景 |
| `virtual_scene_frame: robot_base` | 场景以机械臂基座为坐标参考；不要求存在真实机床工位 |
| `transport` | `recording` 为无网络录制；`mock` 仅允许127.0.0.1；`agilebot` 为显式控制柜连接 |
| `controller_web_origin` | `agilebot` 必填，显式 `http://IPv4:端口`；用于只读型号、DH及运动限幅核对，与轨迹地址可以不同 |
| `initial_command_rad` | 控制器已经接受、当前静止的六轴命令位置；不可使用离线测试起点或仅使用伺服反馈 |
| `initial_velocity_rad_s` / `initial_acceleration_rad_s2` | 本启动方式要求均为零，匹配启动保持包 |
| `initial_command_source` | 实机必须为 `controller_accepted_command_at_rest` |
| `initial_command_unix_s` | 命令快照的Unix秒时间；首次连接前检查不超过30秒，不允许未来时间超过0.5秒 |
| `targets` | 显式给出有序关节目标列表，目标之间停稳后接续 |
| `speed_scale` | 按相同比例缩放速度、加速度及jerk限幅；初次联调默认为0.1 |
| `maximum_target_step_rad` | 相邻目标的单关节最大变化，初次联调默认为0.05 rad |
| `model_identity` | 对应本次加载的URDF、虚拟场景、球模型及场绑定文件SHA-256；从预检结果中读取并核对 |
| `robot_model_confirmed` | 实际机器人符合所加载模型 |
| `identity_joint_mapping_confirmed` | 命令关节的顺序、方向、零位与URDF一致 |
| `bare_flange_confirmed` | 当前没有本球模型未包含的末端工具 |
| `virtual_base_frame_confirmed` | 虚拟场景与机器人基座的坐标约定已核对 |
| `trajectory_mode_ready` | 控制柜实时轨迹模式已就绪；该入口不自动使用NNG RPC切换模式 |
| `audit_original_geometry` | 可选；关闭传输后，对实际送出的1 ms状态执行原始虚拟MORA几何复核，放在周期计时之外 |

预检会重新计算场系数、重排系数、选择界、参考查询点、机器人与虚拟环境文件的哈希。
这包含数GB数据读取，属于启动阶段，不计入16 ms周期。先完成无网络预检、预热相关
缓存，再采集新的真实命令快照执行实际会话；过期命令会在连接前拒绝。

完成机器人和虚拟坐标核对后，使用同一入口读取实机会话：

```bash
bash build-deps/run_microimpc.sh python3 tools/run_optimized_realtime.py \
  --session config/virtual_realtime.local.json \
  --output-dir build-deps/optimized-realtime/hardware_virtual
```

只有配置显式使用 `transport: agilebot`、提供控制柜IPv4地址及匹配的模型确认项时才会
走实机连接。软件无法从现有Agilebot RPC读取“已接受命令状态”；该命令必须由控制器
侧或已有命令发送方提供。`getJointsFeedbackRad()` 返回伺服反馈，不能替代这个输入。

模型当前只支持静态虚拟场景。默认采用恒定30 mm环境净空、1 mm自碰撞阈值以及0.1 mm场修正。
虚拟模型中的初始姿态不满足净空、查询超出场域、目标不可行时会拒绝，不会退回MORA
在线查询或绕过几何验收。当前机构与工具条件不匹配时需要先更新离线资产。

## 4. 模拟柜控验证

`tools/mock_agilebot_controller.py` 仅监听127.0.0.1，模拟16点包的有限队列、16 ms播放
窗口及ACK回压。`tests/offline/test_optimized_realtime_wire.py` 使用真实的C++提供方、
求解器、编码器和TCP客户端，检查多目标时间轴、解析三次轨迹、终包排空，以及ACK
丢失或序号错误后的停止与不提交行为。它不模拟机械臂伺服误差或实际二类停止轨迹。

先运行第2节预检，产生 `smoke/request.json`，再在本机允许回环套接字的环境运行：

```bash
bash build-deps/run_microimpc.sh env \
  LD_LIBRARY_PATH="$PWD/build-deps/optimized-realtime/product-install/lib:$PWD/build-deps/hpipm-modern/install/lib:$PWD/build-deps/sdk-20261014/usr/local/lib:$PWD/build-deps/sdk-20261014/usr/lib:$PWD/build-deps/install/lib" \
  python3 tools/test_optimized_realtime.py --loopback
```

`--loopback` 显式启用套接字测试；普通离线脚本测试默认跳过这些用例。

## 5. 时序与结果范围

`result.json` 和 `report.json` 保存会话、模型身份、有效优化配置、每个实际送出的1 ms
q/v/a状态及逐周期计时。`trace` 中：

- `solve_ms` 包含同步MIR与全部必需的几何/优化/候选验收；
- `fill_ms`、`gate_ms` 是解析填充与发送侧独立限幅复核；
- `send_ms` 是编码及TCP写入，`ack_ms` 只计ACK等待；
- `callback_ms` 是调用方目标推进/诊断耗时；
- `cycle_ms` 覆盖上述阶段及提交，`work_ms = cycle_ms - ack_ms`，用于16 ms非ACK预算；
- `on_segment` 在自身执行前看到初步计时；运行结束后 `RealtimeLoop::diagnostics()`
  和导出的 `trace` 包含回调耗时。

在完成诊断发布前退出的周期另存 `failed_attempt`，并由
`RealtimeLoop::failedAttempt()` 读取，不计作完成周期。其墙钟和非ACK时间包括错误/停止
处理；`failed_attempt_phases` 保存相对上次提交回调的几何/QP计数差。没有失败尝试时
为null。尚未填充的包字段可能为默认值，例如丢失ACK时points仍可能为0；这不代表
没有发送，须结合 `wire`、ACK状态与最终提交状态判断。仅看成功前缀最大值不能
判断一轮通过16 ms。

预测路径在发送前检查剩余预算，发送、提交和回调后的超时也会停止。已被ACK接受的段
不能因随后发生的超时而假装未提交。未被ACK确认的普通段不会提交、不会重传；终包
沿用协议的无ACK发送语义。

丢失ACK并不证明该段没有到达控制柜。错误后的本地命令只表示最后确认提交的状态，
不能直接用作一次新会话的真实起点；重新启动仍须提供新的已接受且静止的命令快照。

原离线9345周期最大15.243 ms不包含柜控链路，不能作为本入口的最大周期数据。
回环模拟只能验证软件、协议及队列模型，实机网络、伺服跟踪、控制柜队列、工具和
实际停止响应仍需在后续虚拟障碍实机实验中单独记录。本入口没有WCET或递归可行性证明。

## 6. 本次验证记录（2026-11-11）

314项C++、138项Python绑定、93项普通离线脚本及8项显式回环用例通过；另跳过1项
可选Python柜控SDK对照。普通离线发现中的8项回环用例默认跳过，单独运行时全部通过。
记录传输的公共入口完成两目标、43周期、720状态，全程未打开TCP。

正常回环同样完成43周期、720状态，最大非ACK工作耗时 **11.147 ms**，包含ACK的
最大周期 **16.087 ms**；模拟FIFO最高2包、无断粮，关闭连接前终包已播放完成。
发送状态通过计时外的原始虚拟几何1 ms复核。该短程起点没有返回激活范围内的环境行，
故其环境最小h记录为null，不据此报告一个精确环境最小距离。

为检查配置提取没有改变控制行为，另以同一新构建重跑完整17目标、1869离线周期。
q/v/a/jerk及目标索引与冻结 `entry7` 结果逐点相同，原几何1 ms复核及解析三次限幅
检查通过，最小原几何h为1.606 mm。但本轮最大计算耗时 **17.812 ms**，2周期超过
16 ms；本入口的预算拒绝机制仍是必需的，不能沿用旧9345周期数据宣称新发送链路
满足16 ms。原始结果、测试日志、源代码与构建身份哈希见
[验证记录](../assets/environment_fields/c12a_frame_30mm/virtual_realtime_validation.json)。

## 7. 上一轮虚拟组的低延迟配置（冻结构建，2026-11-12）

[当前加速验证](virtual_latency_acceleration.md#四路查询rr1与有界驻留的完整本机验证)
记录了原始可行性/代价检查点、同QP中间状态保留及有界几何修正的组合。
显式四路查询、RR1与后台驻留配置完成5轮17目标、9250周期本机模拟柜测试，
最大非ACK工作11.958302ms；含ACK等待最大周期19.611018ms。普通调度的同算法
组合仍有超时，不能省略环境条件引用该结果。额外驻留平均占用3.31745个逻辑CPU，
不修改系统governor；16ms非ACK预算、20ms ACK超时、全几何覆盖及物理界不变。

该轮使用外部驻留辅助进程及其冻结构建；当时的硬件入口拒绝非零检查点及
实验调度。15项回环正常/故障回归和全部五轮的最终审计均已通过；结果及审计哈希见验证资产。
当前显式低延迟入口改为C++进程内驻留，见下节；旧轮耗时不当作新构建或实机测量值。

## 8. 四路低延迟配置的发送入口适配（2026-11-12）

`--profile low-latency` 读取
[`virtual_realtime_low_latency_native.json`](../config/virtual_realtime_low_latency_native.json)，
同时启用四路查询（调用线程加三个查询线程）、第4次原始可行性/代价检查点、
最多16次几何修正、连续列硬行扫描、环境/自碰撞位移下界、RR1及四个
SCHED_IDLE驻留线程。仍保留8次内点上限、32次QP硬行修正、完整原硬行扫描、
全候选几何验收、1 ms解析限幅门控、16 ms非ACK预算及默认20 ms ACK超时。
不兼容的组合在连接前拒绝，不通过去除硬件检查来接入实验选项。

默认CPU为本机的1、2、3、7，最后一项属于调用线程。
`--query-cpus` 可指定四个不同且当前进程允许的CPU；换机器或换CPU后需要重新测量。
RealtimeKit必须允许本进程的RR1请求；申请失败即拒绝启动，不降级后继续发送。
这些设置不修改系统电源策略，也不调整其他进程。

驻留由C++发送进程拥有，设置绝对寿命上限（会话时长上限加30秒），正常结束、
失败和取消均等待线程退出，且在离线原几何审核前完成回收。超出寿命触发取消。
报告另存每线程CPU时间、驻留墙钟和平均额外CPU占用；这部分不能算作免费加速。
**此配置不要再套用外部 `with_cpu_idle_residency.py`**。Python启动器只转发取消信号，
等待原生发送进程退出；无响应时有界升级终止并记录 `forced_termination`。

本轮匹配构建位于 `build-deps/hardware-low-latency/`。产品源码与先前产品二进制
一致，产品前缀通过符号链接复用，并保存 `product_origin.json` 证明；原生发送器
重新构建，启动器再次核验全部身份。该目录不能使用 `--build` 重建，构建脚本拒绝
通过符号链接覆盖冻结前缀。需要完整重建时使用新的独立目录：

```bash
bash tools/build_optimized_realtime.sh build-deps/hardware-virtual
```

本节测量对应上述冻结构建。后续增加几何采样选项后，当前启动器使用第9节的
匹配构建 `build-deps/sampling-density/`；旧前缀不能搭配新源码重记身份。
当前已构建入口的无网络预检命令如下；测试夹具仅用于本地软件检查：

```bash
bash build-deps/run_microimpc.sh python3 tools/run_optimized_realtime.py \
  --build-dir build-deps/sampling-density --profile low-latency \
  --session tests/fixtures/virtual_realtime_session.json \
  --output-dir build-deps/sampling-density/preflight4 --validate-only
```

实机会话仍按第3节复制模板，填入真实的已接受静止命令、显式小目标、模型哈希与
五项确认。先对该会话加 `--validate-only` 预检，随后更新30秒内的命令快照。
准备连接时去掉该参数，启动命令保留同一 `--build-dir` 和 `--profile low-latency`。
初次联调仍从保持目标及小步低速运动开始；本轮没有执行这一真实连接步骤。

基线与低延迟预检都不打开TCP；低延迟预检也不申请RR1或启动驻留线程。
实机模式仍检查模型身份、关节映射、裸法兰和静止命令新鲜度；不能用离线17目标
的起点替代机器人的命令状态。低延迟配置的本地完整测试与本轮计时见
[适配验证记录](../assets/environment_fields/c12a_frame_30mm/hardware_low_latency_adaptation_validation.json)。

本轮软件验证通过21项显式回环用例、5项启动器测试及23种不兼容配置拒绝检查。
驻留的正常/异常/部分启动失败/寿命到期回收检查通过，ASan/UBSan检查通过。
另以Agilebot代码分支连接127.0.0.1模拟柜，用新鲜的测试命令元数据通过启动门控，
在首个运动包之后发送SIGINT：停止指令发出，RR1恢复，四个驻留线程全部回收。
这些是软件测试夹具，不是实际控制器命令或真实机器人的模型确认。

公共启动器的无网络recording运行完成两个目标、34周期、576状态，原几何复核通过。
该短程未返回激活范围内的环境行，环境最小h为null，不据此报告精确环境净空。
随后同一新编译发送器串行执行三轮完整17目标本机模拟柜任务：

| 轮次 | 完整周期 | 平均非ACK工作/ms | 最大非ACK工作/ms | 含ACK最大周期/ms |
| --- | ---: | ---: | ---: | ---: |
| 1 | 1850 | 5.196 | 11.846270 | 20.610880 |
| 2 | 1850 | 5.412 | 11.459436 | 18.693772 |
| 3 | 1850 | 5.287 | 11.357418 | 19.055139 |
| 合并 | 5550 | 5.298 | 11.846270 | 20.610880 |

5550个非ACK工作周期均低于16 ms，包含ACK的周期不作此声明。每轮29632个1 ms
发送状态通过原始虚拟几何复核，环境/自碰撞最小余量分别为2.166857/10.855176 mm；
独立解析传播及连续时间限幅极值审核通过，命令与上一轮选定配置逐点相同。
三轮FIFO最高2包、无断粮、无停止，关闭连接前终包已播放；RR1恢复错误数为0，
驻留均已回收，平均额外占用3.103个逻辑CPU。没有使用外部驻留辅助进程。
以上仅为当前主机的有限本机模拟观测，不是实际控制柜时延或WCET。

## 9. 4N、8N、16N几何采样对比（2026-11-12）

独立驱动新增显式 `--segment-samples 4|8|16`，默认仍为4。对应参数为
`cbf.prediction.segment_samples`：每段包含S-1个内部几何点及其末端，共S点。
N=32、段长16ms及512ms物理预测时域保持；MIR参考仍为N+1个状态，jerk仍为
32段、共192个分量。只增加几何查询及对应阶段硬行，不增加控制段数或TCP点数。

| 采样 | 未来几何位置数（不含初态） | 几何间隔 | 每包执行点 |
| --- | ---: | ---: | ---: |
| 4N | 128 | 4ms | 16×1ms |
| 8N | 256 | 2ms | 16×1ms |
| 16N | 512 | 1ms | 16×1ms |

采用同一新编译驱动、同一产品库、17目标、30mm/1mm净空、0.1mm场修正、四路固定
CPU查询、RR1及四个进程内驻留线程。三组请求只改变 `segment_samples`，不调整
内点上限、merit、停稳、信赖域或任何验收阈值。源码与ABI未改的产品前缀复用，
原生驱动独立构建在 `build-deps/sampling-density/native`；历史前缀未重建。
8N/16N只允许离线、recording和mock，Agilebot模式在连接前拒绝。

### 离线计算：各三轮

此组不带TCP、ACK和播放节拍，逐周期 `computeStep()` 后执行计时外的原几何1ms
审核。离线组不设置周期墙钟拒绝，用于观察更密采样的求解行为及计算需求；
**这没有放宽后面的发送测试预算**。RR1和驻留覆盖整段离线循环及其间审核，
与带节拍发送的调度负载不同，两个口径不能混用。

| 采样 | 完成全部17目标 | 已提交周期合计 | 平均计算/ms | 最大尝试/ms |
| --- | ---: | ---: | ---: | ---: |
| 4N | 3/3 | 5550 | 5.310 | 56.914 |
| 8N | 3/3 | 5565 | 9.819 | 59.544 |
| 16N | 0/3 | 2814，仅失败前缀 | 19.146，仅失败前缀 | 78.935 |

4N每轮1850周期，8N每轮1855周期；各自三轮命令一致，但两种密度的命令不同。
16N三轮均在已提交938周期后、第9个目标拒绝，失败前命令也逐点一致。直接原因是
原merit下降检查：before=0.0392264041272，actual=0.0396486091726；诊断中候选
几何裕度仍为正、box违反量为0。因此这是当前有限迭代配置下的候选验收失败，
不能据此断言整个优化问题无解。失败周期保留原提交状态，未执行该提案。

表中大峰值包含紧循环RR负载下的等待，不能用它替代同轮带节拍发送的最大值。
主机RT带宽只读快照为950000/1000000µs；本次没有采集内核节流事件，不能仅凭
该快照断言长尾原因。所有已提交前缀通过原几何1ms及独立连续时间限幅审核；
16N没有完成全序列，不能把它写成全序列通过。

### 本机模拟柜：保留16ms预算，各三轮

| 采样 | 完整通过 | 每轮已提交周期 | 最大非ACK尝试/ms（含失败） | 结果 |
| --- | ---: | --- | ---: | --- |
| 4N | 3/3 | 1850／1850／1850 | 11.691964 | 全部17目标完成 |
| 8N | 0/3 | 130／130／130 | 16.602209 | 首目标完成后，进入第2目标触发预算拒绝 |
| 16N | 0/3 | 1／0／0 | 18.709613 | 启动后的首次或第二次计算触发预算拒绝 |

4N共5550个完整工作周期，平均非ACK工作5.131467ms；含ACK最大周期23.832640ms。
8N三轮失败尝试分别为16.379160/16.602209/16.231587ms，16N分别为
16.822135/16.421867/18.709613ms。失败尝试计时包含错误/停止处理，不当作完整
17目标序列的最大值。8N已提交390周期的平均9.827364ms只是前缀数据；
16N只成功提交1周期，不报告全工况均值。

8N目标切换失败诊断包含完整QP回退、4次内点调用及32次有界修正，增加的成本既
来自几何，也来自更多硬行的组装、扫描和重解。当前参数下两种密度均未通过发送
预算，默认保持4N。所有实际发送的前缀通过原几何及解析限幅复核；各轮RR1恢复、
驻留回收通过，预算失败后模拟柜收到停止指令。没有实际机器人连接。

### 使用与验证

公共入口的无网络8N预检（16N将8改为16）：

```bash
bash build-deps/run_microimpc.sh python3 tools/run_optimized_realtime.py \
  --build-dir build-deps/sampling-density --profile low-latency \
  --segment-samples 8 --session tests/fixtures/virtual_realtime_session.json \
  --output-dir build-deps/sampling-density/preflight8 --validate-only
```

本次完整发送测试使用 `tools/benchmark_virtual_realtime.py --segment-samples 8`
或16、原 `virtual_realtime_low_latency_native.json`，传输显式为mock，各重复3次。
离线矩阵使用 `tools/benchmark_virtual_latency.py` 和本次目录中的 `matrix.json`，
该矩阵由同一低延迟配置分别增加 `segment_samples: 4/8/16` 组成。

新增原生检查验证三种密度的段内混合硬行实际限制jerk，并验证移除接触后的行释放；
硬件模式拒绝加密采样的检查通过，5项启动器和2项失败计时检查通过。8N和16N的
公共预检均未打开TCP、申请RR1或启动驻留。原几何1ms后审核与16N在线几何采样是
两件不同的事；两者都不构成连续碰撞或WCET证明。

全部18轮尝试、失败前缀、独立极值审核、配置及构建哈希见
[采样密度验证](../assets/environment_fields/c12a_frame_30mm/sampling_density_validation.json)。
可运行 `python3 tools/audit_sampling_density.py` 重新核对当前构建与结果。

## 10. 像 realtime.py 一样在 Python 顶部配置

[example/python/optimized_realtime.py](../example/python/optimized_realtime.py) 提供常量配置
入口。顶部填写 `CONTROLLER_IP`、`START`、`GOALS`、`SPEED`、`MAX_S` 和 `PROFILE`，
无需另外手写会话 JSON。启动时生成 `input_session.json` 并调用现有
`tools/run_optimized_realtime.py`；MIR、求解、1 ms 填充、发送和 ACK 仍在 C++。

默认 `CONTROLLER_IP=""` 只录制，不打开网络；`START=None`、`GOALS=[]` 要求调用方
明确填写，没有默认的实机起点或离线 17 目标。保持测试可填写 `GOALS=[START.copy()]`。
各关节位置用 rad。默认 `SPEED=0.1`、`PROFILE="low-latency"`，匹配构建为
`build-deps/openloop-transfer`。七路对照用 `--profile baseline`。

填写后执行预检：

```bash
bash build-deps/run_microimpc.sh python3 example/python/optimized_realtime.py --validate-only
```

预检不发送。结果在 `example/python/output/optimized_realtime/result.json`，其中的
`model_identity` 可供核对。需要强制录制时使用：

```bash
bash build-deps/run_microimpc.sh python3 example/python/optimized_realtime.py --recording
```

真实发送须填写控制柜 IP、从控制器已接受静止命令获得的 `START` 及其真实采集时间
`INITIAL_COMMAND_UNIX_S`，并完成原入口要求的 `MODEL_IDENTITY` 和五项硬件确认。
脚本不自动生成时间戳或替调用方确认模型。静止快照连接前仍须在 30 秒内。
填写后不带 `--validate-only`／`--recording` 才会进入配置的真实发送路径：

```bash
bash build-deps/run_microimpc.sh python3 example/python/optimized_realtime.py
```

本入口保留原初始命令契约、16 ms 预算、模型/几何/限幅验收和取消回收；不启用
反馈闭环或队列预算宽限。N=32、MIR direct、30 mm／1 mm 等配置由原共享控制配置
及绑定资产提供，不在顶部增加改后不生效的同名常量。原 `realtime.py` 保留。
