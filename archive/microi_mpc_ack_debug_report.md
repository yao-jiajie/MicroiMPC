# MicroiMPC `send/ACK` 超时调试报告

## 1. 报告范围

- 调试日期：2026-08-25
- 上位机 IP：`192.168.31.104`
- 控制器 IP：`192.168.31.55`
- Python：3.10
- 包版本：`microi-mpc 0.1.0`
- RPC：TCP/WebSocket `5600`
- 实时轨迹：TCP `5604`
- 关节反馈：UDP `5605`
- 控制周期：`0.004 s`，即 `4 ms`
- 抓包文件：`/home/eiir/Downloads/microi_5604.pcap`

本报告基于 Python 脚本、wheel 内的 `.pyi` stub、ELF 导出符号、二进制字符串、离线计算结果和一次 `5604/TCP` 抓包。当前没有 MicroiMPC C++ 源码，因此不能直接指出具体源码行。

## 2. 最终现象

程序能够完成以下步骤：

1. 连接 RPC `5600`。
2. 获取机械臂当前关节位置。
3. 调用 `setTrajectoryControlFifoSize`。
4. 调用 `enterTrajectoryControl`。
5. 建立 TCP `5604` 连接。
6. 发送握手帧及若干正常轨迹帧。
7. 收到 `ACK0` 到 `ACK6`。

随后程序报错：

```text
warmup  8 computeStep + reset
loop  dt=0.004s  speed=0.1  rpc+tcp
loop failed: kTimeout: send/ACK: ACK timeout
```

## 3. 已确认的事实

### 3.1 基础网络正常

- 上位机通过 `enp5s0` 到达控制器。
- 控制器的 `5600` 和 `5604` 端口均可连接。
- 抓包中没有 TCP 重传、丢段或校验错误。
- 控制器没有在失败点立即关闭 TCP 连接。

因此，这不是 IP、路由、防火墙或普通网络丢包问题。

### 3.2 RPC 已经正常工作

程序能够通过 RPC：

- 获取真实关节反馈。
- 设置轨迹 FIFO。
- 进入轨迹控制状态。

早期出现的 `5600 Connection refused` 已经解决，与当前故障无关。

### 3.3 UDP 订阅失败不是当前退出原因

此前出现：

```text
subscribeJointStream failed (continuing without UDP)
```

脚本已使用：

```python
USE_FEEDBACK = False
```

关闭 UDP 反馈后，`send/ACK` 超时仍然存在。因此 UDP `5605` 订阅失败是另一个兼容性或控制器配置问题，但不是本次 TCP ACK 超时的直接原因。

### 3.4 本地 MPC 和 CBF 计算正常

使用抓包时对应的原地保持姿态离线计算了 12 个控制周期：

- 所有 `compute_step()` 均求解成功。
- 所有位置、速度和加速度均为有限值。
- 最大位置变化约为 `0.0043 mrad`，不存在明显首帧跳变。
- warmup 能正常完成，且 warmup 后执行了 `reset(start)`。

因此，当前证据不支持“OSQP 首次计算太慢”“CBF 产生大跳变”或“轨迹点包含 NaN/Inf”等判断。

## 4. 抓包分析

### 4.1 抓包概况

```text
FIFO=4（第一次抓包）：
Number of packets: 25
Capture duration:   0.253553 s
File size:          4309 bytes

FIFO=1（第二次抓包）：
Number of packets: 17
Capture duration:   0.233681 s
File size:          2549 bytes
```

TCP 会话建立正常。上位机发送长度前缀加 protobuf `TrajectorySegment`，控制器返回 ASCII ACK。

### 4.2 FIFO=4 应用层时序

| 轨迹序号 | 包内轨迹时间 | 控制器响应 |
|---:|---:|---|
| 0 | 0 ms | `ACK0` |
| 1 | 4 ms | `ACK1` |
| 2 | 8 ms | `ACK2` |
| 3 | 12 ms | `ACK3` |
| 4 | 16 ms | `ACK4` |
| 5 | 20 ms | `ACK5` |
| 6 | 24 ms | `ACK6` |
| 7 | 28 ms | 无应用层 ACK |

`seq=7` 的 TCP payload 已被控制器内核确认收到。大约 44.8 ms 后，控制器只返回了普通 TCP ACK，没有返回 `ACK7`。

上位机等待 100 ms 后发送停止帧。控制器同样只确认收到 TCP 字节，没有返回停止帧所需的应用层 ACK。最后上位机关闭连接，控制器返回 RST。

这说明：

> 数据已经到达控制器 TCP 栈，但控制器轨迹应用从 `seq=7` 开始不再产生协议 ACK。

这不是“ACK 在网络中丢失”。

### 4.3 FIFO=1 对照结果

将脚本改为 wheel stub 默认值：

```python
FIFO_SIZE = mim.constants.DEFAULT_AGILEBOT_FIFO_SIZE  # 1
```

重新运行并抓包后得到：

| 轨迹序号 | 包内轨迹时间 | 控制器响应 |
|---:|---:|---|
| 0 | 0 ms | `ACK0` |
| 1 | 4 ms | `ACK1` |
| 2 | 8 ms | `ACK2` |
| 3 | 12 ms | 无应用层 ACK |

失败的 `seq=3` 已经被控制器 TCP 栈确认接收。控制器约 47.9 ms 后只返回普通 TCP ACK，没有返回 `ACK3`。上位机等待 100 ms 后发送停止帧，停止帧同样只有 TCP 确认，没有应用层 ACK。

两次抓包对比如下：

| FIFO 设置 | 最后成功 ACK | 首个无 ACK 序号 | 成功接收的应用层 ACK 数量 |
|---:|---:|---:|---:|
| 1 | `ACK2` | 3 | 3 |
| 4 | `ACK6` | 7 | 7 |

FIFO 从 1 增加到 4 后，控制器能够额外接收并确认 4 个点，但最终仍停止响应。这是非常强的相关性：控制器端入队容量随 FIFO 设置增加，但轨迹点没有被持续消费。

### 4.4 `seq=7` 数据本身

失败帧字段如下：

```text
seq:       7
traj time: 28 ms
q (deg):   [116.635146809, 60.798641685, -49.948936694,
             37.922552669, -66.515222229, -89.939313762]
velocity:  [-0.000219976, -0.002064240, -0.000208863,
            -0.000349340,  0.000631922,  0.000077231]
accel:     [ 0.016797002,  0.048489843,  0.016711427,
             0.037320088, -0.065506639, -0.008426221]
```

`seq=6` 到 `seq=7` 连续、平滑，时间戳严格增加 4 ms。未发现单点数值异常。

## 5. DT 如何传递

脚本中的：

```python
DT = 0.004
```

用于三处逻辑：

1. `cfg.control_period = DT`：状态估计和运动学限幅周期。
2. `cfg.mpc.dt = DT`：MPC 预测步长。
3. `RealtimeLoopConfig.period_s`：实时发送节拍和包内轨迹时间。

抓包已经验证包内轨迹时间为 `0, 4, 8, ..., 28 ms`，发送间隔也约为 4 ms。因此下位机收到的是明确的 4 ms 轨迹，不存在把 `0.004` 错当成 `0.004 ms` 的情况。

建议源码中显式设置：

```python
loop.period_s = DT
```

当前即使未显式设置，wheel 默认值也是 `0.004`，所以这不是本次故障根因。

## 6. FIFO stub 和二进制结论

wheel stub 暴露：

```python
class AgilebotClientConfig:
    fifo_size: int

class AgilebotRealtimeClient:
    def set_fifo_size(self, fifo_size: int) -> None: ...
```

常量默认值：

```python
DEFAULT_AGILEBOT_FIFO_SIZE = 1
```

二进制符号和字符串确认 `set_fifo_size()` 调用控制器 RPC：

```text
motion_control/axis_group/setTrajectoryControlFifoSize
```

反汇编确认 RPC 成功后，`set_fifo_size()` 也会更新客户端内部的 `fifo_size`。因此下面两种设置不会形成长期不一致：

```python
cfg.fifo_size = FIFO_SIZE
client.set_fifo_size(FIFO_SIZE)
```

但是 stub 没有暴露以下能力：

- FIFO 预填充数量。
- 批量发送多个点。
- 异步发送与异步 ACK 接收。
- 查询控制器 FIFO 当前占用量。

`RealtimeLoop` 的行为仍是同步逐点：

```text
computeStep -> send one point -> wait ACK -> sleep to next deadline
```

循环不会读取 `fifo_size` 并提前灌入对应数量的轨迹点。

### 6.1 FIFO 对照结论

FIFO=1 和 FIFO=4 的对照已经完成。失败序号明确随 FIFO 变化：

```text
FIFO=1 -> ACK0..ACK2，seq=3 无 ACK
FIFO=4 -> ACK0..ACK6，seq=7 无 ACK
```

因此，FIFO 参数确实已被控制器应用。问题不是 `set_fifo_size()` 没生效，也不是客户端 config 与 RPC 数值不一致。

## 7. 当前判断

### 7.1 最可能：控制器轨迹缓冲区没有被消费

FIFO=1 时控制器确认 3 个点后停止，FIFO=4 时确认 7 个点后停止。FIFO 增加 3，成功容纳的点也增加 4，但两次最终都表现为：

1. 控制器 TCP 栈收到完整轨迹帧。
2. 控制器不再返回应用层 ACK。
3. TCP 连接仍然存在。
4. 停止帧也不再获得应用层 ACK。

这更符合“控制器端轨迹入队缓冲区被写满，但执行/消费线程没有取走轨迹点”，而不是普通 FIFO 下溢。可能原因包括：

- RPC 返回成功，但控制器没有真正进入可消费轨迹的状态。
- 伺服、自动模式、安全状态或外部控制状态不满足执行条件。
- 当前固件还需要额外的启动、提交或预填充协议步骤。
- MicroiMPC 的 `enterTrajectoryControl`/发送顺序与该固件不兼容。
- 控制器轨迹执行线程启动后立即因内部报警退出。

### 7.2 次可能：控制器固件与 wheel 协议实现不一致

wheel 元数据将该客户端标为 Alpha/M1，并写有“柜上开环/短程待跑”。控制器能解析前几个 protobuf 和序号，但可能在持续轨迹、FIFO 语义、时间戳或停止协议上与此 wheel 的实现版本不一致。

### 7.3 次可能：控制器进入轨迹模式后发生内部报警

RPC `enterTrajectoryControl` 成功不代表伺服侧能够持续消费轨迹。控制柜可能在随后发生：

- 伺服或安全状态变化。
- 外部轨迹 watchdog 报警。
- FIFO 空或 FIFO 策略错误。
- 轨迹会话被其他任务抢占。

这类错误可能只记录在控制柜日志或示教器报警中，而不会通过 `5604` 返回 NACK。

### 7.4 不太可能：单个轨迹点非法

失败点的位置、速度、加速度和时间戳均连续且有限。控制器也没有返回协议错误文本或 NACK。因此目前没有证据支持 `seq=7` 数值越界。

## 8. 已排除或基本排除

- Python 导入和动态库问题。
- `libspdlog` 问题。
- 控制器 IP 或路由错误。
- `5600`、`5604` 端口未监听。
- TCP 丢包、重传或连接建立失败。
- UDP 反馈订阅导致主循环退出。
- START/GOAL 大范围运动导致首帧跳变。
- MPC warmup 失败。
- CBF 首帧产生大幅修正。
- `DT=0.004` 单位传递错误。
- 单纯把 ACK timeout 从 20 ms 增加到 100 ms 可以解决问题。

## 9. 建议的下一步

### 9.1 FIFO 对照已完成

FIFO=1 与 FIFO=4 的失败序号已证明控制器缓冲容量发生变化，但缓冲没有被持续消费。后续不需要继续盲目尝试更多 FIFO 数值；FIFO 设置越大，只会让超时发生得更晚，不能解决消费端未运行的问题。

### 9.2 查看控制柜同一时刻的报警

重点查看抓包失败时间附近是否出现：

- `Motion-2008`
- trajectory FIFO empty/underflow
- external trajectory timeout
- servo not ready
- safety stop
- trajectory session exited

控制柜日志是确定“为什么不回 ACK7”的最直接证据。

### 9.3 C++ 源码应增加的诊断

建议在客户端源码中记录：

- 每帧 `seq`、轨迹时间、发送时间和 ACK 延迟。
- 超时前最后成功 ACK 序号。
- `enterTrajectoryControl` 的完整 RPC 返回值。
- 设置 FIFO 的请求值和控制器返回值。
- ACK 超时后再次查询控制器轨迹状态和报警状态。
- 停止帧的 ACK 结果，不要只拼接到异常字符串。

### 9.4 C++ 源码需要优先验证的状态机

在实现 FIFO 预填充之前，应先确认控制器消费线程为什么没有运行：

1. 记录 `setTrajectoryControlFifoSize` 的原始返回值。
2. 记录 `enterTrajectoryControl` 的原始返回值和控制器状态码。
3. 进入后立即查询轨迹模式、伺服、自动模式和安全状态。
4. 在发送每个点后记录发送序号、ACK 序号及控制器 FIFO 占用量（若 API 支持）。
5. ACK 超时时再次查询轨迹状态和报警码。

只有确认控制器确实要求预填充后，才应设计发送窗口。单纯设置 `sleep=False` 会更快填满当前没有被消费的缓冲区；根据 FIFO=1/4 抓包结果，它不会解决根因。

### 9.5 使用厂商样例做基线

使用同一控制器、同一姿态和同一 4 ms 周期运行厂商官方轨迹文件播放器：

- 官方播放器也在约 28 ms 停止：优先查控制柜状态或固件。
- 官方播放器正常、MicroiMPC 失败：对比两者首帧、FIFO 设置顺序、预填充方式、时间字段和 ACK 策略。

## 10. 最终结论

当前故障不是普通网络 ACK 丢失，而是：

> 控制器已经收到 `seq=7` 的完整 TCP 轨迹帧，但控制器轨迹应用在约 28 ms 后停止返回应用层 ACK。

FIFO=1/4 对照进一步证明控制器的入队缓冲容量随 FIFO 设置变化，但轨迹没有被持续消费。最值得优先验证的是控制柜是否真正进入轨迹执行状态、伺服/自动/安全条件、控制器报警，以及当前固件是否要求额外的启动或提交步骤。没有控制柜日志或 C++ 源码时，无法进一步证明是哪一个内部状态阻止了消费线程。