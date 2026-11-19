# C12B 只读参数响应样本

`agilebot_c12b_motion_parameters.bin` 是 2026-11-17 读取实际 GBT-C12B V3
`/rpc/param_manager/getParamInfoList`（参数组 1）的 NNG 响应，1899 字节，包含
4 字节小端 RPC 哈希及 protobuf 消息。读取未申请运动控制权或改变参数。
该固件版本为 `0.0.0.20261103.Cobot-1eg-develop.a2f2e27d`。

SHA-256：`f5af1c14bc89813e7af85f83b73b828b84e7c7f8718a3422e3e16ea32c7e5f7e`。

样本用于验证 `ParamInfo.value` 的不透明字节按 little-endian int32/double/bool
解码，尤其不能将 double 字节当作嵌套 protobuf。测试不访问控制器。
原始采集配置及来源见 `assets/robot_models/agilebot_c12b_v3/source/hardware_profile.json`。
