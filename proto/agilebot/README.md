# Agilebot / JBT realtime protocol assets

Vendored wire definitions for **JBT (Agilebot GBT) C12A** realtime trajectory
control. Source: Agilebot IR.A Python SDK (`Agilebot.IR.A`).

| Path | Role |
| --- | --- |
| [`motion_trajectory.proto`](motion_trajectory.proto) | RT payload: `TrajectorySegment` / `FeedbackJointState` |
| [`motion_trajectory.options`](motion_trajectory.options) | SDK max_count hints |
| [`rpc/`](rpc/) | enter/exit/FIFO/subscribe / rpc_table / getJointsFeedBack wrappers |

Protocol narrative and ports: [`docs/protocol_agilebot_realtime.md`](../../docs/protocol_agilebot_realtime.md).  
Python reference copy: [`archive/code/JBT_realtime.py`](../../archive/code/JBT_realtime.py).

C++ client: `include/microi_mpc/transport/` (`AgilebotRealtimeClient`).
The RT path encodes proto2 itself (no libprotobuf). Default send path is
TCP :5604 / UDP :5605, 16 fixed 1 ms points per segment.
NNG remains a link dependency for optional `use_rpc` (`ws://:5600`).
