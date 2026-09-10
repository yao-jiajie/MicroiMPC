/*
 * microi_mpc - Agilebot realtime wire codec (no libprotobuf)
 *
 * Encodes / decodes the vendored proto2 messages in proto/agilebot/.
 * The RT path keeps protobuf off the public headers and off the link line.
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "microi_mpc/error.h"
#include "microi_mpc/types.h"

namespace microi_mpc::transport
{

    /// Units on the Agilebot TCP/UDP/RPC joint arrays.
    ///
    /// GBT TrajectorySegment position / velocity / acceleration arrays are
    /// radians, rad/s and rad/s^2. Degrees remains available only for explicit
    /// compatibility with non-trajectory SDK paths.
    enum class JointWireUnit
    {
        Degrees,
        Radians,
    };

    struct TrajTime
    {
        std::uint32_t sec = 0;
        std::uint32_t nsec = 0;
    };

    struct JointFeedback
    {
        JointPosition position{};     // [rad]
        JointPosition velocity{};     // [rad/s]
        JointPosition effort{};
        TrajTime time_stamp{};
        bool has_velocity = false;
    };

    struct RealtimeCommand
    {
        JointPosition position{};        // [rad]
        JointPosition velocity{};        // [rad/s]
        JointPosition acceleration{};    // [rad/s^2]
        std::uint32_t seq = 0;
        bool last_fragment = false;
        double time_from_start_s = 0.0;
        TrajTime trajectory_time_stamp{};
    };

    struct AckParse
    {
        bool ok = false;
        bool is_stop = false;
        std::uint32_t seq = 0;
    };

    struct RpcTableEntry
    {
        std::string method;
        std::uint32_t hash = 0;
    };

    /// SDK `camel_convert_to_snake`: drop the first character, `/` → `_`.
    /// `/rpc_motion_control_...` becomes the method string the table is keyed by.
    [[nodiscard]] std::string rpcMethodFromPath(std::string_view path);

    [[nodiscard]] JointPosition jointsToWire(const JointPosition& rad, JointWireUnit unit) noexcept;
    [[nodiscard]] JointPosition jointsFromWire(const JointPosition& wire, JointWireUnit unit) noexcept;
    [[nodiscard]] TrajTime secondsToTrajTime(double seconds) noexcept;
    [[nodiscard]] double trajTimeToSeconds(const TrajTime& t) noexcept;

    /// proto2 TrajectorySegment payload (no TCP length prefix).
    [[nodiscard]] std::string encodeTrajectorySegment(const RealtimeCommand& cmd, JointWireUnit unit);
    /// One TCP segment, official-style: many 1 ms samples, one seq / ACK.
    [[nodiscard]] std::string encodeTrajectorySegment(const std::vector<RealtimeCommand>& points, JointWireUnit unit);

    /// Inverse of encodeTrajectorySegment. Each point inherits the segment seq;
    /// last_fragment is copied onto the last sample only.
    struct DecodedSegment
    {
        std::vector<RealtimeCommand> points;
        std::uint32_t total_points = 0;
        std::uint32_t seq = 0;
        bool last_fragment = false;
        TrajTime trajectory_time_stamp{};
    };
    [[nodiscard]] Result<DecodedSegment> decodeTrajectorySegment(std::string_view bytes, JointWireUnit unit);

    /// 二类停止 payload: empty point list, seq 0, timestamps 0.
    [[nodiscard]] std::string encodeStopSegment();

    /// TCP:5604 frame: `!I` length + payload, or little-endian int32 -1 + payload.
    [[nodiscard]] std::string frameTcp(const std::string& payload, bool stop_prefix);

    struct TcpFrame
    {
        std::string payload;
        bool stop_prefix = false;
    };
    [[nodiscard]] Result<TcpFrame> unframeTcp(std::string_view frame);

    [[nodiscard]] AckParse parseAck(std::string_view text);
    /// Remove and return one ACK token from a TCP receive buffer. Preserves a
    /// following coalesced token (for example ACK0ACK1) for the next call.
    [[nodiscard]] std::optional<std::string> popAck(std::string& buffer);

    [[nodiscard]] Result<JointFeedback> decodeFeedback(std::string_view bytes, JointWireUnit unit);
    /// Inverse of decodeFeedback; used by tests and a UDP mock.
    [[nodiscard]] std::string encodeFeedback(const JointFeedback& fb, JointWireUnit unit);

    /// RPC request bodies (header.time_stamp=0, authority=ADMINISTRATOR=3).
    [[nodiscard]] std::string encodeRpcVoidRequest();
    [[nodiscard]] std::string encodeRpcInt32Request(std::int32_t data);
    [[nodiscard]] std::string encodeRpcStringRequest(std::string_view data);

    /// Native-endian uint32 hash prefix (SDK `struct.pack('I', hash)`).
    /// Written little-endian; Agilebot cabinets are LE.
    [[nodiscard]] std::string wrapRpc(std::uint32_t hash, const std::string& payload);
    [[nodiscard]] Result<std::string> unwrapRpc(std::string_view framed, std::uint32_t expected_hash);

    [[nodiscard]] Result<std::vector<RpcTableEntry>> decodeRpcTableResponse(std::string_view payload);
    [[nodiscard]] Result<std::uint64_t> decodeUint64Response(std::string_view payload);
    [[nodiscard]] Result<std::vector<double>> decodeDoubleListResponse(std::string_view payload);

    inline constexpr char kRpcEnterTrajectory[] = "rpc_motion_control_axis_group_enterTrajectoryControl";
    inline constexpr char kRpcExitTrajectory[] = "rpc_motion_control_axis_group_exitTrajectory";
    inline constexpr char kRpcSetFifo[] = "rpc_motion_control_axis_group_setTrajectoryControlFifoSize";
    inline constexpr char kRpcSubscribeJoint[] = "rpc_motion_control_axis_group_setSubscribeJointParams";
    inline constexpr char kRpcGetJointsFeedback[] = "rpc_motion_control_axis_group_getJointsFeedBack";

}  // namespace microi_mpc::transport
