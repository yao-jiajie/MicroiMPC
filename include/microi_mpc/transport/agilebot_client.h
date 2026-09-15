/*
 * microi_mpc - Agilebot realtime client (TCP :5604 / UDP :5605)
 *
 * The send path matches the cabinet example: TCP TrajectorySegment + ACK,
 * optional UDP FeedbackJointState. NNG :5600 (enter / FIFO / getJoints) is
 * optional behind AgilebotClientConfig::use_rpc; the official file player
 * never opens it.
 */

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "microi_mpc/constants.h"
#include "microi_mpc/error.h"
#include "microi_mpc/transport/agilebot_codec.h"
#include "microi_mpc/types.h"

namespace microi_mpc::transport
{

    /// What the RT loop talks to. The hardware client implements this;
    /// tests use a recorder.
    class RealtimeTransport
    {
       public:
        virtual ~RealtimeTransport() = default;

        [[nodiscard]] virtual Result<void> sendCommand(const RealtimeCommand& cmd) = 0;
        /// One TrajectorySegment. Default sends each point as its own segment
        /// (tests / recorder). The cabinet client packs them in one TCP frame.
        [[nodiscard]] virtual Result<void> sendSegment(const std::vector<RealtimeCommand>& points);
        [[nodiscard]] virtual Result<void> sendStop() = 0;
        [[nodiscard]] virtual Result<void> waitAck(std::uint32_t seq) = 0;
        [[nodiscard]] virtual Result<bool> pollFeedback(JointFeedback& out) = 0;
    };

    struct AgilebotClientConfig
    {
        std::string controller_ip;
        std::uint16_t rpc_port = constants::kAgilebotRpcPort;
        std::uint16_t tcp_port = constants::kAgilebotTrajectoryPort;
        std::uint16_t udp_port = constants::kAgilebotFeedbackPort;
        double rpc_timeout_s = 3.0;
        double ack_timeout_s = 0.020;
        /// Informational snapshot of the controller FIFO depth (RPC
        /// kRpcSetFifo, range 1-10). The client does not send it on connect:
        /// setting this field alone changes nothing, call setFifoSize() (which
        /// needs use_rpc) to apply a new depth.
        int fifo_size = constants::kDefaultAgilebotFifoSize;
        /// Dial ws://IP:5600 for enter / FIFO / getJoints / subscribe RPC.
        /// Off by default: the cabinet example only uses :5604 / :5605.
        bool use_rpc = false;
    };

    /// In-tree Agilebot IR.A realtime client. The RT path does not use the
    /// Python SDK; this is the C++17 implementation of the same wire.
    class AgilebotRealtimeClient : public RealtimeTransport
    {
       public:
        explicit AgilebotRealtimeClient(AgilebotClientConfig config);
        ~AgilebotRealtimeClient() override;

        AgilebotRealtimeClient(const AgilebotRealtimeClient&) = delete;
        AgilebotRealtimeClient& operator=(const AgilebotRealtimeClient&) = delete;

        [[nodiscard]] Result<void> connect();
        [[nodiscard]] Result<void> disconnect();

        [[nodiscard]] Result<void> setFifoSize(int fifo_size);
        [[nodiscard]] Result<void> enterTrajectoryControl();
        [[nodiscard]] Result<void> exitTrajectoryControl();
        [[nodiscard]] Result<void> subscribeJointStream();
        [[nodiscard]] Result<void> unsubscribeJointStream();

        /// Servo joints from `getJointsFeedBack`, converted to rad. The :5600
        /// list is degrees; TCP :5604 and UDP :5605 stay rad on the wire.
        /// Do not use this as the first streamed command unless the arm is at
        /// rest (command ≈ servo).
        [[nodiscard]] Result<JointPosition> getJointsFeedbackRad();

        [[nodiscard]] Result<void> sendCommand(const RealtimeCommand& cmd) override;
        [[nodiscard]] Result<void> sendSegment(const std::vector<RealtimeCommand>& points) override;
        [[nodiscard]] Result<void> sendStop() override;
        [[nodiscard]] Result<void> waitAck(std::uint32_t seq) override;
        [[nodiscard]] Result<bool> pollFeedback(JointFeedback& out) override;

        [[nodiscard]] bool connected() const noexcept { return connected_; }
        [[nodiscard]] bool inTrajectory() const noexcept { return in_trajectory_; }
        [[nodiscard]] const std::string& localIp() const noexcept { return local_ip_; }
        [[nodiscard]] const AgilebotClientConfig& config() const noexcept { return config_; }

       private:
        struct NngSocket;
        struct TcpSocket;
        struct UdpSocket;

        [[nodiscard]] Result<void> rpc(const char* method, const std::string& request, std::string& response);
        [[nodiscard]] Result<void> fetchRpcTable();
        /// One NNG request/response round trip: wrap `request` under `hash`,
        /// send it, and return the unwrapped payload. `what` names the call in
        /// send/receive error messages.
        [[nodiscard]] Result<std::string> nngRequest(std::uint32_t hash, const std::string& request, const char* what);
        [[nodiscard]] Result<std::uint32_t> methodHash(const char* method) const;
        [[nodiscard]] Result<void> tcpConnect();
        void tcpClose() noexcept;
        [[nodiscard]] Result<void> sendTcp(const std::string& payload, bool stop_prefix);
        [[nodiscard]] Result<std::string> recvAckText();
        [[nodiscard]] Result<void> resolveLocalIp();
        [[nodiscard]] Result<void> requireRpc(const char* what) const;
        [[nodiscard]] Result<void> bindFeedbackSocket();

        AgilebotClientConfig config_{};
        std::unique_ptr<NngSocket> nng_;
        std::unique_ptr<TcpSocket> tcp_;
        std::unique_ptr<UdpSocket> udp_;
        std::mutex rpc_mutex_;
        std::string local_ip_;
        std::string ack_buffer_;
        std::vector<RpcTableEntry> rpc_table_;
        bool connected_ = false;
        bool in_trajectory_ = false;
        bool subscribed_ = false;
    };

}  // namespace microi_mpc::transport
