# C12B 长任务队列估计修正（2026-11-24）

## 当前通信恢复配置及此前结论纠正

**2026-11-25操作者完整17+10实机已通过。** `20261125_130306_715312`完成
24,994周期，所有27目标验收及结束实际停稳核对通过，状态1／1／0、活动报警为空。
本轮未重现原第18目标截止。缓存下限为10，原硬约束和队列准入保持；这是一轮
实机通过观察，不构成独立时钟漂移或最大耗时保证。见
[实机记录](../assets/environment_fields/c12b_proxy_30mm/cache10_full27_hardware_validation.json)。

**当前17+10入口已同步为缓存下限10（2026-11-25）。** 进入轨迹TCP前设置10并
要求成功，不再覆盖为1。18项Python和2项C++检查通过；配置拒绝时零轨迹连接、
零发送。完整3包本机回环完成27目标／24,994周期，队列无断供，运动状态、停稳与
ACK审计通过；本轮未复用整段原凸代理采样证据。代理未运行实机运动，操作者当前
已完成静止保持和复位，27目标发送命令见[适配记录](c12b_hardware_adaptation.md)。
完整证据见[本轮报告](../assets/environment_fields/c12b_proxy_30mm/cache10_full27_preparation_validation.json)。
以下“入口仍写1、尚待静止复测”等描述均是同步前的历史状态。

**恢复10后的短时静止通讯已实机通过（2026-11-25 11:17操作者运行）。**
`20261125_111713_220836`使用原native16、paced、逐包ACK及20 ms上限，完成
63包／1.008 s、62个数据ACK，最大12.154 ms；末包带结束标记，不等待ACK。
柜端确认完整seq0～62，执行核正常回Idle、伺服2→1并退出至STANDBY，无本轮
缺点或ERR；只读状态1／1／0。该结果支持缓存参数回归线索，尚未覆盖长运动。
危险目标入口仍自动写1，接回前须先同步。见
[静止实机复测证据](../assets/environment_fields/c12b_proxy_30mm/cache10_hold_validation.json)。

**2026-11-25已按授权恢复柜端缓存下限为10，通信待复测。** 原生NNG RPC返回0，
柜端11:13:57日志确认`trajectory_control_fifo_lower_limit_=10`及配置更新成功。
未进入轨迹模式、未发送轨迹，前后状态均为控制2／伺服3／机器人0。历史日志确认
成功前最近一次设置为10，之后改为3、再改为1，今天启动仍加载1；回退主机代码
没有恢复该柜端配置。参数单位仍不能解释为16 ms包数，且成功时没有直接读回值。
原复位／通讯入口不设置缓存；危险目标实验入口仍自动设置1，接回前需单独同步。
见[当前状态与静止复测命令](c12b_hardware_adaptation.md)及
[恢复证据](../assets/environment_fields/c12b_proxy_30mm/cache10_restoration_validation.json)。

已通过网页只读文件接口取得最新完整柜端日志，保存于
`build-deps/hardware-checks/c12b_log_retrieval_20261125/20261125093913.latest.log`。
它覆盖10:54故障：第682点后执行核取不到下一点，随后仍处理seq43～48，最后
返回ERR。下述“尚缺同轮完整日志”是取得该文件之前的历史进度。

**2026-11-25 10:54 observe实机仍由柜端错误中止。** 49个已发送包全部收到
ACK0～48，主机发送间隔15.949～16.064 ms，最大迟到0.096 ms；755.295 ms处
解析到明确ERR后才停止。没有ACK年龄／待确认数量门槛，观测到的最大未确认3包
不是发送限制。柜端历史再见System-2001及Servo-2024；应定位确认之后向执行核
持续供点的链路，不能再以本轮“等ACK造成主机停发”解释。下一步需要10:54:44
对应的完整柜端日志；旧日志只覆盖到09:52。见
[最新实机证据](../assets/environment_fields/c12b_proxy_30mm/hold_ack_observe_failure_analysis.json)。

**2026-11-25新增明确不以ACK阻塞发送的静止对照。** 使用
`python3 example/python/c12b_hold_window.py --mode send --ack-policy observe`。
固定63包／1.008 s，16点／包，两包预填后每16 ms发送；ACK迟到、缺失或未确认
数量不改变发送时刻。后台仍识别ERR、断连和无效回复，发送错过整周期或中断仍
结束；末包正常结束后在有限排空时间内继续收集确认。分开报告短流发送完成与
确认检查通过，不把缺ACK当作成功。它取消的是本独立诊断的主机确认窗口，不设置
柜端FIFO，也不启用复位／MPC运动。19项本机检查通过，实机待操作者执行，见
[配置与命令](c12b_hardware_adaptation.md)及
[验证](../assets/environment_fields/c12b_proxy_30mm/hold_ack_observe_validation.json)。

**2026-11-25按要求回到16点／16 ms固定节拍保持复测。** 使用现有独立入口
`python3 example/python/c12b_hold_window.py --mode send --ack-policy progress20`，
两包预填后每16 ms发送一包，ACK独立接收，最多三包未确认。没有修改二进制或
柜端FIFO。本机串行ACK模型63包／62 ACK通过，平均发送间隔16.002 ms、最大
时隙迟到0.165 ms；实机由操作者恢复正常使能、确认静止后运行，尚无本轮通过结论。
详细准备记录见[C12B适配记录](c12b_hardware_adaptation.md#16点16-ms固定节拍保持复测准备2026-11-25)。

**18:33推进计时实机仍失败，当前分开处理计时误拒绝与持续轨迹流故障。**
操作者`20261124_183328_657403`使用本机已验证的`progress20`二进制，完成49包
发送、48个正常ACK，0运动包。首ACK20.495 ms；最大成功ACK总年龄44.728 ms，
后续有序ACK观测最大间隔16.971 ms，均未触发本模式截止。发送间隔范围为
15.945～16.094 ms，最大时隙迟到0.170 ms。最后seq48发送完成仅2.655 ms就收到
`ECONNRESET`，不是主机等待到期。之后停止写入遇到Broken pipe，不能当作独立
停止故障再靠重发处理。柜端历史再次记录`System-2001`连续轨迹数据接收超时和
`Servo-2024`状态切换超时。实机通信尚未恢复，继续增大ACK等待不能防止此重置。

ACK总年龄前段从约37 ms增至44.7 ms，seq41后快速缩短，seq42／43几乎连续读取；
此前17:21保持也出现过故障前ACK变快。因此不能把ACK变快解释为底层消费健康。
本轮发送稳定仍不能证明内部准入、转发或伺服队列没有缺口。证据与推断范围见
[推进计时实机失败分析](../assets/environment_fields/c12b_proxy_30mm/hold_progress_failure_analysis.json)。

未再修改发送器、ACK策略或柜端参数。对同一起点在本机捕获63个native16完整包，
按归档厂家Protobuf描述解码、检查必需字段与1 ms时间戳并原样重编码通过；长度
4062～4083字节。另用原冻结通讯入口验证`sdk10`厂家示例字段组合：10点／包、
线上点时间戳填零、逐包确认后再发，101包回环和描述解码通过。回环不证明固件
兼容性；网卡读数当前无错误也不能排除该次TCP重传。下一步由操作者处理报警并
恢复正常使能、确认静止后，仅运行这个报文／发送方式对照：

```bash
python3 example/python/c12b_comm_test.py \
  --mode hold --start-source stationary-feedback \
  --wire-profile sdk10 --send-schedule burst --ack-timeout-ms 100
```

`burst`在此指不插入主机固定时隙，仍逐包等待ACK后才发下一包，不是无确认灌入。
100 ms仅为静止诊断的有界观察窗，不改变MPC配置，也不代表16 ms性能验收。
不设置FIFO；若仍由柜端报相同轨迹流错误并关闭连接，应带本轮证据核对该开发固件
的实时流兼容性和缓存配置，不再通过超时或缓存数值试探宣称恢复。

以下是此前严格模式与推进计时实现的历史记录，不能当作最新实机通过结论。

**18:26原始跟踪已确认迟到ACK，新增可选的有界推进计时对照。**
`20261124_182634_209604`中，ACK0正常返回；主机约在首包发送后24.463 ms发送停止，
ACK1随后在34.886 ms被读到，即距第二包发送系统调用返回31.454 ms。再之后，
53.124 ms处读到连接重置。两次数据ACK观测间隔15.968 ms；没有捕获到ERR文本或
无编号停止ACK。可以确认主机停止先于观测到的连接重置，不能证明重置由停止造成，
也不能仅凭这两个ACK定义固件的内部准入／消费语义。原始证据见
[本次跟踪分析](../assets/environment_fields/c12b_proxy_30mm/hold_window_trace_analysis.json)。

原`packet20`给每个预填包从发送完成起独立计20 ms，因此第二包虽然随后被确认，
仍提前触发停止。现独立保持入口增加显式`--ack-policy progress20`，默认仍为
`packet20`，原复位／MPC／产品库保持。新策略同时保留三个上限：首ACK40 ms；有
待确认包时，距上次有序ACK或本包发送完成两者较晚时刻最多20 ms；每包从发送
完成起总等待最多52 ms。后者防止排队等待无限累积。这些值是有界诊断参数，未声称
厂家规定或柜端安全容量。两包预填、固定16 ms发送、主机最多三包未确认、不设置
FIFO、不重发以及失败退出保持。

本机串行16 ms ACK模型中，`packet20`复现1 ACK后停止，`progress20`完成63包／
62 ACK，无模型播放空档。13项检查覆盖原严格模式、新模式正常推进、首ACK超时、
后续停滞、单包52 ms总等待、丢失／错序／ERR／断连和中断。本机结果不能证明
该固件已恢复通信，也不能把此前全部故障改判为计时误拒绝，见
[推进计时验证](../assets/environment_fields/c12b_proxy_30mm/hold_window_progress_validation.json)。

操作者在厂家界面处理报警、恢复正常使能并确认静止后，下一次只运行有界保持对照：

```bash
python3 example/python/c12b_hold_window.py --mode send --ack-policy progress20
```

新模式仍只保持当前位置，不用于复位或MPC。以下为严格模式及前轮诊断的历史记录。

**固定节拍保持实机仍失败，暂不接入复位或MPC。** 操作者运行
`20261124_181619_888301`，二进制与本机验证相同；三包分别约在0、0.163、16.235 ms
开始发送，首两包确已预填，最大时隙迟到0.071 ms。首ACK在20 ms截止前未返回，
0运动包，停止确认和Exit成功。结束六次反馈不变、最大位置差0.001644°，但控制／
伺服状态为2／5，健康状态检查失败，不能仅凭停止ACK声称柜端正常。
只读历史仍见18:16:55的`System-2001`连续轨迹数据接收超时；柜端事件只有秒精度，
且与主机有时钟偏移，尚不能证明它在主机停止之前发生或就是首ACK超时的原因。

这次排除了“ACK等待阻塞后续两包发送”作为本次的解释，未证明唯一根因。接下来
需要原始TCP接收字节，尤其是停止清理期间是否出现迟到编号ACK：现有`sendStop()`
会消费迟到数据ACK再等待无编号停止ACK，因此结果中的0 ACK只指正常接收阶段。
保持20 ms门槛、三包主机窗口及无缓存设置RPC，不继续试探FIFO数值。
如操作者继续诊断，在厂家界面恢复正常使能并确认静止后，使用同一入口外层跟踪：

```bash
strace -f -ttt -T -yy -s 256 -e trace=network,poll,ppoll \
  -o build-deps/c12b_hold_window_wire.log \
  python3 example/python/c12b_hold_window.py --mode send
```

外层跟踪会影响时序，目的仅是区分迟到ACK、ERR与EOF，不用于性能测量。
实机结果和只读证据已写入
[固定节拍保持验证](../assets/environment_fields/c12b_proxy_30mm/hold_window_validation.json)。

**独立保持入口的实现与本机准备记录如下，不能代替上述实机结果。** 新增
`example/python/c12b_hold_window.py`，默认`--mode validate`不联网；`--mode send`
由操作者显式启动。自动读取0.5 s静止反馈后，全程只发送这一关节位置，速度与
加速度为零。63包共1008个1 ms点，由C++一个发送线程和一个有序ACK接收线程执行。
先连续发送两包，随后固定16 ms时隙；主机最多三包未确认，不设置柜端FIFO参数。
每包ACK从发送完成起计20 ms绝对截止，既不重新计时也不把较晚收到的ACK当作合格。
启动错过整包时长、发送错过整时隙、窗口满且临近截止、ERR、错序ACK、断连及中断
均停止，不重发。先收束ACK线程再发送停止，避免两个接收者争读停止ACK。

新入口独立构建于`build-deps/c12b-hold-window`，仅它使用保留ERR及按剩余截止接收
的诊断客户端；额外接收方法位于仅本实验使用的生成头中，为非虚成员，不改变类字段或虚表，不
安装到产品。原成功版复位／通讯／MPC入口和冻结产品库保持，主机三包窗口不声称
控制柜真实播放容量为三包。

本机异步ACK模型重放前53次实机ACK等待时长，并为余下9个非末包使用显式15 ms
延迟，63包／62 ACK通过，播放空档为0，末包断连前完成；末包按协议不请求ACK。
首两包间隔0.039 ms、最大已接收ACK年龄17.588 ms、主机最大未确认3包。本机还
覆盖30 ms ACK、丢失／错序ACK、ERR、断连、中断退出以及拒绝运动／缓存覆盖输入；
这不代表真实柜端已通过，见
[固定节拍保持验证](../assets/environment_fields/c12b_proxy_30mm/hold_window_validation.json)。

操作者先处理现有报警、恢复使能并确认静止，然后只执行：

```bash
python3 example/python/c12b_hold_window.py --mode send
```

结束自动检查实际静止状态、关节偏差和活动报警。先保留这一独立保持结果，暂不
使用旧复位／MPC入口验证新时序；它们尚未集成该发送方式。

本轮按用户要求继续做离线／回环测试，没有发送实机轨迹。新增
`tools/replay_c12b_ack_schedule.py`重放已捕获的53个成功ACK及写入时序。在“主机写完
即入队、随后立即按1 ms/点消费”的明确模型下，逐包等待复现17次供数空档，累计
12.108 ms，最大4.036 ms；同样ACK滞后与迭代开销下，先发两包和最多3包未确认的
时序模型均为零空档。ACK从写入完成到被主机看到最大19.827 ms。它们是同一捕获
数据的反事实模型，不是柜内队列测量，未模拟1核内部停顿，也不证明实机已恢复。

另以`tools/c12b_ack_replay/cabinet_error.patch`隔离验证接收修正：保留柜端ERR原文，
正确处理分段ERR及与编号ACK合并的ERR，而不把它解释成停止确认。通过独立CMake
构建生成修补后的客户端，不改产品源文件、冻结产品库或活动实机二进制。
原成功版仍为`2f8f08…`，其完整构建检查保持通过。该接收修正只改善错误报告，
不解决1核数据超时；实际部署前仍需验证供数／转发链路。测试与模型记录见
[ACK回放测试记录](../assets/environment_fields/c12b_proxy_30mm/ack_replay_testing_validation.json)。

**原始TCP已确认显式柜端错误（17:21保持测试）。** `20261124_172113_242971`
收到ACK0～ACK52；等待seq53时先读到`ERR: Error level triggered`，随后才收到
EOF。此前最大ACK等待16.845 ms，没有一次超过20 ms。本次0运动包，停止发送时
TCP已关闭，因此没有停止确认。只读厂家详情将`System-2001 / BM_DTC_E02`解释为
“1核在连续运行轨迹没有结束时，1核轨迹点数据接收超时”。这一点定位到柜端连续
轨迹数据链路；仍不能区分TCP接收、内部转发或伺服消费的具体失效环节。

初始发送0与发送1相隔20.002 ms，每包内容仅16 ms；恢复版的顺序是逐包等ACK，
没有实际并发两包预填。后续最大计划时隙迟到8.156 ms，未达到发送器整槽16 ms
的拒绝门槛。seq44以后ACK等待显著变短，也不能单独视为消费恢复的证据。
`recvAckUntil()`当前把ERR留在缓冲区等待ACK，直到EOF才报关闭，因此用户摘要
掩盖了先到的明确错误文本；这一日志缺口并非底层轨迹接收超时的修复。
当前源代码及活动发送器不改，完整原始日志已固定保存，见
[证据与推断边界](../assets/environment_fields/c12b_proxy_30mm/cabinet_error_trace_analysis.json)。

**成功版实际复测失败，暂不再调整配置或重复复位。** 操作者日志
`c12b_reset/20261124_165926_494865`确认与15:32成功版本构建身份完全一致，
首ACK20.087 ms超时，1包静止保持、0运动包，停止确认成功；操作者已通过网页
关机重启过。两个硬件快照逐叶对比仅9个时间戳字段不同，无非时间戳字段变化。
这证明恢复主机版本未恢复实机通信，不证明某一个不可见柜端状态是根因。

当前保持成功版，不重新加入缓存设置RPC或修改ACK门槛。若操作者要继续采集证据，
在厂家界面恢复使能、确认静止后，使用外层跟踪运行一次原静止保持入口：

```bash
strace -f -ttt -T -yy -s 128 -e trace=network,poll,ppoll \
  -o build-deps/c12b_ack_trace.log \
  python3 example/python/c12b_comm_test.py --mode hold --start-source stationary-feedback
```

该命令不调用缓存设置RPC、不改变起点或执行复位，原客户端保持20 ms ACK上限；
日志包含TCP发送、原始ACK字节、停止等待及握手RPC。ptrace会影响时序，不能把
该次耗时作为实时性能测量。已在不改成功二进制的本机迟到ACK模型验证跟踪能看见
超时后到达的数据ACK和独立停止确认；它尚不能解释实机的同类表象。

**当前先复现成功基线，不再通过复位脚本改变柜端缓存。** 按用户要求，复位入口、
通讯帮助脚本、原生发送器及相应测试已恢复到`71fe146`，实际二进制`2f8f08…`与
同日15:32成功记录完全匹配；`ensure_native()`检查不会把它替换成诊断版本。
同起点生成的全部1 ms轨迹CSV与首包报文逐字节一致。当前命令仍为
`python3 example/python/c12b_reset.py --mode send`，由操作者执行。
本轮没有连接实机或修改柜端参数；柜端运行状态不会随软件回退恢复。危险目标实验
入口本次未恢复，先验证复位链路。诊断版本、缓存1与原始跟踪试验保留在
`build-deps/c12b-success-reproduction/diagnostic_version/`及既有试验记录中；下文
`--controller-cache-frames`和`--trace-wire`命令属于被隔离诊断版，当前复位基线
帮助脚本不提供这些新增选项。验证见
[成功版本复现记录](../assets/environment_fields/c12b_proxy_30mm/successful_reset_reproduction.json)。

同日成功／失败的完整对照现已补齐，见
[前后通信差异记录](../assets/environment_fields/c12b_proxy_30mm/before_after_communication_comparison.json)。
`c12b_reset/20261124_153257_674067`成功204包；`20261124_154315_064777`失败于
第49包，0运动包。两次`build_identity.json`逐项相同（复位二进制`2f8f08…`），
静态请求、机器人模型、底层库以及保存的固件／参数／控制状态均相同；起点最大
差异约0.001431°。首ACK由9.582 ms变19.145 ms，随后由6.702 ms变15.786 ms。

两次中间的`c12b_dangerous_goals/20261124_154237_797552`新增了模式内
`setFifoSize(3)`，而原预算失败轮`20261124_144917_480554`没有缓存设置RPC，
产品库和QP覆盖库哈希也相同。复位入口不运行该队列预算估计。因此当前优先回归
线索是新增缓存RPC及柜端运行状态影响，而非复位源码／报文升级或MPC计算变慢；
这不是唯一因果证明。之前未先完成这个同版本实机对照就连续改启动和缓存参数，
证据不足。参数1的后续实机测试也失败，不能把库默认1当作已读出的原工作值。

**实机恢复尚未通过。** 操作者保持日志`20261124_163248_298154`确认缓存参数1
设置成功（50.092 ms，轨迹连接前），但首ACK仍在20.088 ms超时；0运动包，停止
在5.652 ms后获得确认。只读历史仍见轨迹流超时及后续状态切换报警。因此不能将
缓存参数1的准备回环称作实际恢复，也不能从停止确认推断ACK0是否迟到。

此前诊断版新增显式`--trace-wire`，只允许静止保持，在原生客户端外层用`strace`记录
TCP发送、接收和poll原始结果至`tcp_syscalls.log`，包含停止等待阶段。它不代替
协议客户端、不放宽20 ms门槛、不更改RPC参数；跟踪会影响时序，不作性能测量。
工具与ptrace权限检查在读取硬件状态及发送前进行；不可用时退出，不执行轨迹。

以下为诊断版历史用法，当前成功基线已先恢复，不执行此命令：

```bash
python3 example/python/c12b_comm_test.py --mode hold --start-source stationary-feedback \
  --controller-cache-frames 1 --send-schedule paced --ack-timeout-ms 20 --trace-wire
```

下文参数1配置属于尚未通过实机的恢复尝试。本机正常保持与首ACK延迟30 ms两种
跟踪检查通过：后者保留20 ms超时和独立停止确认，原始记录可见`ACK0ACK`一起
到达，28项通讯回归通过。该模型不能推断上述实机也发生相同事件，需实际跟踪。

此前将`setTrajectoryControlFifoSize(3)`解释为“实机播放FIFO最多3个16 ms包”，并
使回环RPC直接改变模型FIFO深度，这个对应关系没有得到固件验证，现撤回该解释。
[厂家接口说明](https://dev.svfactory.com/docs/sdk/zh/3-cpp/3-methods/3.9-trajectory.html#_3-9-5-实时轨迹)
称其为FIFO设置，但未说明与本项目报文包数、ACK发布及播放进度的对应关系。
项目原注释将其称为`cache_frame`，也不能替代固件实测。当前只读参数仍为
`trajectory fifo size=200`和`trajectory fifo limit size=100`，不能直接换算成3包。

操作者首次设置3的日志`20261124_154237_797552`中，模式内设置RPC额外耗时
51.086 ms；两个启动ACK合计约31.0 ms，尚未进入MPC便因估计余量不足退出。
随后复位旧版首包超时、48包后断流，以及双包先发新版首包超时均有记录，不能把
单纯增加预填改动说成已解决实机故障。该关联仍不足以证明唯一柜端根因。

危险目标独立诊断构建为`build-deps/c12b-dangerous-hardware-cachefix`。此前诊断版复位
入口和该危险目标入口均在NNG连接后、轨迹TCP连接和Enter之前显式设置缓存参数1。
当前复位入口已先恢复成功基线，不再执行设置；危险目标实验入口暂保留原配置。
设置被拒绝则不打开轨迹TCP、不进入模式、不发送轨迹；原模式进入顺序仍为TCP后
Enter。模式内不再插入缓存设置RPC。参数1是本轮通信恢复配置，不宣称是播放深度
或已知的实机旧值。没有读取播放占用或自动推断原值；实机由操作者显式启动。

本机FIFO仍独立默认3包（48 ms），启动预填2包（32 ms），与RPC参数1分开。
当前正常回环验证缓存RPC发生时TCP未打开、模型FIFO仍为3；拒绝路径验证零轨迹。
此前[实机FIFO同步报告](../assets/environment_fields/c12b_proxy_30mm/fifo3_hardware_sync_validation.json)
只保留为旧实现历史，不能作为实机3包容量的证据。当前验证见
[通信恢复报告](../assets/environment_fields/c12b_proxy_30mm/communication_recovery_validation.json)。

先由操作者在厂家界面处理报警、恢复使能并静止，再做原生静止保持：

```bash
python3 example/python/c12b_comm_test.py --mode hold --start-source stationary-feedback \
  --controller-cache-frames 1 --send-schedule paced --ack-timeout-ms 20
```

这条命令保持当前位置、不执行MPC或复位位移。只有该链路确认正常后再执行原复位
命令；若缓存参数在Enter前被拒绝，记录错误并停止，不能自动改为模式内重试。
保持诊断现在也保存`build_identity.json`，记录入口、机器人模型和原生二进制身份，
避免把旧日志误归为新版本。

补充本机时序验证采用相同复位起点／目标、独立3包模型与缓存RPC参数1：前50个
ACK分别增加15 ms发布延迟时，完成364包、5824样本，无播放空档；最大ACK等待
16.641 ms（含本机开销）。将旧实机前两次等待19.620759／15.741526 ms作为模型
发布延迟时，累计约35 ms已超过两包32 ms预填，当前发送器以错过整时隙拒绝后续
发送，只有两包静止保持，停止得到确认。首ACK延迟30 ms的测试仍按20 ms门槛
停止，也没有运动包。这些是显式合成延迟试验，不是原实机播放时刻的重建，不能
保证参数1使真实柜端ACK变快，也没有扩大ACK门槛或预填数来掩盖问题。

下文完整27目标3包回环在加入设置RPC前完成；4包完整回环与2包失败前缀也属于
各自容量及构建下的历史记录，不能表述为此次新构建的全程实机验证。

3包日志位于`build-deps/c12b-dangerous-hardware-queueclock/mock27_fifo3`：27目标全部
完成，共24,994个MPC周期、24,996包、24,995个ACK，无队列空缺或协议停止，末包在
断连前播放完成。平均完整工作7.923 ms、观测最大23.914 ms，最大ACK等待15.157 ms；
MPC请求与2包组逐项相同。命令及连续时间物理限幅审计通过，未重复原凸代理查询。
见[3包缓存验证记录](../assets/environment_fields/c12b_proxy_30mm/fifo3_validation.json)。

2包复测日志位于`build-deps/c12b-dangerous-hardware-queueclock/mock27_fifo2`。前16目标
完成；累计提交1934周期，失败包`seq=1936`在求解阶段未发送、未提交。该次估计
余量26.730645 ms，扣除发送及准入预留后的预算23.230645 ms，失败尝试耗时
24.484402 ms。程序请求协议停止，命令状态保持。缓存设为2包并不意味着每周期
一定可用32 ms计算：仍必须给发送和队列估计裕度留出时间。
该配置与失败前缀审计见[2包缓存验证记录](../assets/environment_fields/c12b_proxy_30mm/fifo2_validation.json)。

时基修正只调整`c12b_dangerous_goals.py --mode`的独立实机组；上述通信恢复另涉及复位
和显式保持诊断入口。27目标、MIR直达参考、
QP20、N32／512 ms、速度0.5倍／加速度和jerk各1倍、4N球／场与SHUA硬几何验收、
1 ms物理限幅及危险目标连续200周期停稳要求保持。未修改`c12b_first_goal.py`、
产品默认值或已验证的QP运行库，也未由代理发送实机命令。

## 已记录故障

实机日志`example/python/output/c12b_dangerous_goals/20261124_144917_480554`中，
原17目标在2029周期完成。第18目标执行1132周期后，下个周期`seq=3163`触发
`prediction batch deadline`。已发送的3163包均有ACK，结束后控制状态、活动报警及
静止反馈检查通过；失败周期没有发送和提交。

旧估计按以下公式计算，时间单位为秒：

\[
H_{old}=D_{ack}-1.001(t-t_0)-0.005.
\]

`D_ack`是已确认入队的采样时长，`t0`是首包写入前的主机单调时钟。
0.1%的快时钟假设未在该实机上标定，却持续扣减整个运行时长。
故障处主机已运行50.542371586 s，这项额外扣减为50.542371586 ms。

| 故障处项目 | 旧估计 | 新标称估计 |
| --- | ---: | ---: |
| 已ACK轨迹时长 | 50,608 ms | 50,608 ms |
| 扣除固定5 ms后的估计余量 | 10.086042 ms | 60.628414 ms |
| 扣除发送与准入预留后的计算预算 | 6.586042 ms | 32 ms（达到上限） |

此前几个周期的求解耗时约7.2 ms，因此已经无法装入旧的6.586 ms预算。
这里的32 ms是上限，不是每周期固定提供的预算。

## 当前时基与保留的保护

独立危险目标组改为明确的**标称主机时间轴估计**：

\[
H_{nom}=D_{ack}-(t-t_0)-0.005,
\]
\[
B=\min(0.032,\ H_{nom}-0.003-0.0005).
\]

`B < 1 ms`拒绝准入。发送前仍检查估计余量大于3 ms及本轮绝对截止，单次完整
工作量不得超过32 ms。只计成功ACK的16点报文，ACK重复、乱序、时间倒退或失败
会使估计失效；不会在ACK到来时重置首包时间原点，也不把未ACK或最终无ACK报文
算作新增余量。缺包或主机持续停顿仍会耗尽余量并停止。

这是工程估计，**不是控制柜队列遥测或时钟同步测量**。固定5 ms裕度不能证明
任意长时间的独立时钟漂移都被覆盖；旧版在`rate <= 1.001`假设下的保守性推导
也不能套用到当前标称估计。新报告记录`clock_policy=nominal_host_timeline`、
`clock_rate_validated=false`、`playback_telemetry=false`及累计速率扣减为零。
兼容字段`consumption_rate_upper_assumption=1.0`仅描述所选计算模型，不能当作
实测上界。若需要抵抗已知的独立时钟误差，必须另行测量或接入控制柜播放进度，
不能靠无依据地截断或重置累计误差来声称已证明队列安全。

时基修正阶段构建位于`build-deps/c12b-dangerous-hardware-queueclock`，原实机准备与日志资产
保持原身份。C++错误路径先请求协议停止，再构造故障诊断JSON；诊断增加失败包号、
目标、阶段、实际预算、耗时、估计余量及是否提交，避免只留下笼统的超时报错。

## 结果标志

结束后的`hardware_postcheck_passed`及`physical_stop_verified`只表示新鲜反馈中的
静止与命令停点核对结果，不再要求整条任务成功。`task_completed`与`passed`仍要求
原生任务完成、正常退出及结束检查全部通过。

因此用原故障日志重算：`physical_stop_verified=true`，但
`native_passed=false`、`task_completed=false`、`passed=false`。这没有修改原始记录，
也不把一次静止观察解释为连续跟踪或控制柜停止动力学的认证。

## 验证

`tools/replay_c12b_queue_clock.py`只读原实机时间戳，按3163个ACK和3162次准入重放，
Python独立算式与C++新计账器结果一致。故障处预算从6.586042 ms恢复为32 ms；
它是相同日志的反事实计算，不代表实机已经重新跑通。

C++回归还覆盖约1、50、400、900秒标称消费模型下不随总时长增长的固定余量、
真正的无新增ACK耗尽、重复／跳号／反向时间ACK及预算边界。时基修正阶段的完整
本机回环采用4包FIFO验证长任务，不再只依赖先前64包大余量模型；当时没有设置
实际控制柜FIFO；之后的RPC映射纠正与通信恢复见本文开头。

完整4包FIFO回环已经通过27目标、24,994个MPC周期及24,996包，24,995个ACK，
无队列空缺或协议停止，末包在断连前播放完成。平均完整工作8.633 ms、最大
25.494 ms，最大ACK等待15.185 ms；末次估计余量58.498 ms。回环的报文、停稳和
连续时间运动限幅独立审计通过，没有重复原凸代理逐样本审计。

两包FIFO下的丢ACK和断连测试均拒绝提交首个失败运动周期、保留命令状态并请求
协议停止，没有重发或自动重试；断连后的停止请求不能解释为控制柜收到停止。
14项Python检查和2项C++检查通过。详见
[修正验证记录](../assets/environment_fields/c12b_proxy_30mm/queue_clock_fix_validation.json)及
[实机时间戳重放图](../build-deps/c12b-dangerous-hardware-queueclock/hardware_log_replay/queue_clock_replay.png)。
这些结论限于标称时基模型、记录重放和本机回环，新的实机27目标运行尚未执行。

```bash
# 编译并检查配置，不连接机械臂
python3 example/python/c12b_dangerous_goals.py --mode validate

# 重放已有实机时间戳，不连接机械臂
python3 tools/replay_c12b_queue_clock.py

# 本机默认最大缓存3包（48 ms），启动仍预填2包
python3 example/python/c12b_dangerous_goals.py --mode mock

# 操作者先验证静止保持，再复位；危险目标仍须从已完成的复位命令开始
python3 example/python/c12b_comm_test.py --mode hold --start-source stationary-feedback \
  --controller-cache-frames 1 --send-schedule paced --ack-timeout-ms 20
python3 example/python/c12b_reset.py --mode send
python3 example/python/c12b_dangerous_goals.py --mode send
```
