#include "microi_mpc/transport/agilebot_client.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <nng/nng.h>
#include <nng/protocol/reqrep0/req.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <sstream>
#include <vector>

namespace microi_mpc::transport
{
    namespace
    {
        using Clock = std::chrono::steady_clock;

        int timeoutMs(double seconds)
        {
            if (seconds <= 0.0)
            {
                return 1;
            }
            return static_cast<int>(seconds * 1000.0 + 0.5);
        }

        void setSocketTimeout(int fd, double seconds)
        {
            timeval tv{};
            const int ms = timeoutMs(seconds);
            tv.tv_sec = ms / 1000;
            tv.tv_usec = (ms % 1000) * 1000;
            setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        }

        Result<void> sendAll(int fd, std::string_view bytes)
        {
            size_t sent = 0;
            while (sent < bytes.size())
            {
                const ssize_t n = ::send(fd, bytes.data() + sent, bytes.size() - sent, MSG_NOSIGNAL);
                if (n < 0)
                {
                    if (errno == EINTR)
                    {
                        continue;
                    }
                    return Result<void>::failure(ErrorCode::kCommunicationError,
                                                 std::string("TCP send failed: ") + std::strerror(errno));
                }
                sent += static_cast<size_t>(n);
            }
            return Result<void>::success();
        }

        std::string nngError(int rv) { return nng_strerror(rv); }
    }  // namespace

    struct AgilebotRealtimeClient::NngSocket
    {
        nng_socket sock{};
        bool open = false;

        ~NngSocket()
        {
            if (open)
            {
                nng_close(sock);
            }
        }
    };

    struct AgilebotRealtimeClient::TcpSocket
    {
        int fd = -1;

        ~TcpSocket()
        {
            if (fd >= 0)
            {
                ::close(fd);
            }
        }
    };

    struct AgilebotRealtimeClient::UdpSocket
    {
        int fd = -1;

        ~UdpSocket()
        {
            if (fd >= 0)
            {
                ::close(fd);
            }
        }
    };

    AgilebotRealtimeClient::AgilebotRealtimeClient(AgilebotClientConfig config) : config_(std::move(config)) {}

    AgilebotRealtimeClient::~AgilebotRealtimeClient() { static_cast<void>(disconnect()); }

    Result<void> AgilebotRealtimeClient::resolveLocalIp()
    {
        const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0)
        {
            return Result<void>::failure(ErrorCode::kCommunicationError,
                                         "could not open UDP socket to resolve local IP");
        }
        sockaddr_in dest{};
        dest.sin_family = AF_INET;
        dest.sin_port = htons(config_.tcp_port);
        if (inet_pton(AF_INET, config_.controller_ip.c_str(), &dest.sin_addr) != 1)
        {
            ::close(fd);
            return Result<void>::failure(ErrorCode::kInvalidArgument,
                                         "controller_ip is not IPv4: \"" + config_.controller_ip + "\"");
        }
        if (::connect(fd, reinterpret_cast<sockaddr*>(&dest), sizeof(dest)) != 0)
        {
            ::close(fd);
            return Result<void>::failure(ErrorCode::kCommunicationError,
                                         std::string("local IP resolve connect failed: ") + std::strerror(errno));
        }
        sockaddr_in local{};
        socklen_t len = sizeof(local);
        if (getsockname(fd, reinterpret_cast<sockaddr*>(&local), &len) != 0)
        {
            ::close(fd);
            return Result<void>::failure(ErrorCode::kCommunicationError, "getsockname failed");
        }
        char buf[INET_ADDRSTRLEN] = {};
        if (inet_ntop(AF_INET, &local.sin_addr, buf, sizeof(buf)) == nullptr)
        {
            ::close(fd);
            return Result<void>::failure(ErrorCode::kCommunicationError, "inet_ntop failed");
        }
        ::close(fd);
        local_ip_ = buf;
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::requireRpc(const char* what) const
    {
        if (config_.use_rpc && nng_ != nullptr && nng_->open)
        {
            return Result<void>::success();
        }
        return Result<void>::failure(ErrorCode::kSessionNotReady,
                                     std::string(what) + " needs NNG :5600; set AgilebotClientConfig::use_rpc");
    }

    Result<void> AgilebotRealtimeClient::connect()
    {
        if (connected_)
        {
            return Result<void>::success();
        }
        if (config_.controller_ip.empty())
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "controller_ip is empty");
        }

        if (!config_.use_rpc)
        {
            if (auto ip = resolveLocalIp(); !ip)
            {
                return ip;
            }
            // Do not open :5604 here. Preview / viz can sit for minutes;
            // GBT alarms (Servo-2024 / Motion-2008) if the TCP session is
            // idle. enterTrajectoryControl() connects just before send.
            connected_ = true;
            return Result<void>::success();
        }

        nng_ = std::make_unique<NngSocket>();
        int rv = nng_req0_open(&nng_->sock);
        if (rv != 0)
        {
            nng_.reset();
            return Result<void>::failure(ErrorCode::kCommunicationError, "nng_req0_open: " + nngError(rv));
        }
        nng_->open = true;
        const int ms = timeoutMs(config_.rpc_timeout_s);
        nng_socket_set_ms(nng_->sock, NNG_OPT_SENDTIMEO, ms);
        nng_socket_set_ms(nng_->sock, NNG_OPT_RECVTIMEO, ms);

        std::ostringstream url;
        url << "ws://" << config_.controller_ip << ':' << config_.rpc_port;
        rv = nng_dial(nng_->sock, url.str().c_str(), nullptr, 0);
        if (rv != 0)
        {
            nng_.reset();
            return Result<void>::failure(ErrorCode::kNotConnected, "nng_dial " + url.str() + ": " + nngError(rv));
        }

        if (auto table = fetchRpcTable(); !table)
        {
            nng_.reset();
            return table;
        }
        if (auto ip = resolveLocalIp(); !ip)
        {
            nng_.reset();
            rpc_table_.clear();
            return ip;
        }
        connected_ = true;
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::disconnect()
    {
        if (subscribed_)
        {
            static_cast<void>(unsubscribeJointStream());
        }
        if (in_trajectory_)
        {
            static_cast<void>(sendStop());
            if (config_.use_rpc)
            {
                static_cast<void>(exitTrajectoryControl());
            }
        }
        tcpClose();
        in_trajectory_ = false;
        udp_.reset();
        nng_.reset();
        rpc_table_.clear();
        connected_ = false;
        local_ip_.clear();
        return Result<void>::success();
    }

    Result<std::uint32_t> AgilebotRealtimeClient::methodHash(const char* method) const
    {
        for (const auto& entry : rpc_table_)
        {
            if (entry.method == method)
            {
                return Result<std::uint32_t>::success(entry.hash);
            }
        }
        return Result<std::uint32_t>::failure(ErrorCode::kProtocolError,
                                              std::string("RPC method not in table: ") + method);
    }

    Result<void> AgilebotRealtimeClient::rpc(const char* method, const std::string& request, std::string& response)
    {
        if (nng_ == nullptr || !nng_->open)
        {
            return Result<void>::failure(ErrorCode::kNotConnected, "NNG socket is not open");
        }
        auto hash = methodHash(method);
        if (!hash)
        {
            return Result<void>::failure(hash.code, hash.message);
        }
        const std::string framed = wrapRpc(hash.value, request);
        std::lock_guard<std::mutex> lock(rpc_mutex_);
        int rv = nng_send(nng_->sock, const_cast<char*>(framed.data()), framed.size(), 0);
        if (rv != 0)
        {
            return Result<void>::failure(rv == NNG_ETIMEDOUT ? ErrorCode::kTimeout : ErrorCode::kCommunicationError,
                                         "nng_send: " + nngError(rv));
        }
        void* buf = nullptr;
        std::size_t n = 0;
        rv = nng_recv(nng_->sock, &buf, &n, NNG_FLAG_ALLOC);
        if (rv != 0)
        {
            return Result<void>::failure(rv == NNG_ETIMEDOUT ? ErrorCode::kTimeout : ErrorCode::kCommunicationError,
                                         "nng_recv: " + nngError(rv));
        }
        std::string raw(static_cast<const char*>(buf), n);
        nng_free(buf, n);
        auto payload = unwrapRpc(raw, hash.value);
        if (!payload)
        {
            return Result<void>::failure(payload.code, std::move(payload.message));
        }
        response = std::move(payload.value);
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::fetchRpcTable()
    {
        if (nng_ == nullptr || !nng_->open)
        {
            return Result<void>::failure(ErrorCode::kNotConnected, "NNG socket is not open");
        }
        const std::string framed = wrapRpc(constants::kAgilebotRpcTableHash, encodeRpcVoidRequest());
        std::lock_guard<std::mutex> lock(rpc_mutex_);
        int rv = nng_send(nng_->sock, const_cast<char*>(framed.data()), framed.size(), 0);
        if (rv != 0)
        {
            return Result<void>::failure(rv == NNG_ETIMEDOUT ? ErrorCode::kTimeout : ErrorCode::kCommunicationError,
                                         "rpc table send: " + nngError(rv));
        }
        void* buf = nullptr;
        std::size_t n = 0;
        rv = nng_recv(nng_->sock, &buf, &n, NNG_FLAG_ALLOC);
        if (rv != 0)
        {
            return Result<void>::failure(rv == NNG_ETIMEDOUT ? ErrorCode::kTimeout : ErrorCode::kCommunicationError,
                                         "rpc table recv: " + nngError(rv));
        }
        std::string raw(static_cast<const char*>(buf), n);
        nng_free(buf, n);
        auto payload = unwrapRpc(raw, constants::kAgilebotRpcTableHash);
        if (!payload)
        {
            return Result<void>::failure(payload.code, std::move(payload.message));
        }
        auto table = decodeRpcTableResponse(payload.value);
        if (!table)
        {
            return Result<void>::failure(table.code, std::move(table.message));
        }
        rpc_table_ = std::move(table.value);
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::setFifoSize(int fifo_size)
    {
        if (fifo_size < 1)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "fifo_size must be >= 1");
        }
        if (auto rpc_ok = requireRpc("setFifoSize"); !rpc_ok)
        {
            return rpc_ok;
        }
        std::string response;
        if (auto st = rpc(kRpcSetFifo, encodeRpcInt32Request(fifo_size), response); !st)
        {
            return st;
        }
        auto data = decodeUint64Response(response);
        if (!data)
        {
            return Result<void>::failure(data.code, std::move(data.message));
        }
        if (data.value != 0)
        {
            return Result<void>::failure(ErrorCode::kProtocolError,
                                         "setFifoSize returned " + std::to_string(data.value));
        }
        config_.fifo_size = fifo_size;
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::tcpConnect()
    {
        tcp_ = std::make_unique<TcpSocket>();
        tcp_->fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (tcp_->fd < 0)
        {
            tcp_.reset();
            return Result<void>::failure(ErrorCode::kCommunicationError, "TCP socket() failed");
        }
        const int yes = 1;
        setsockopt(tcp_->fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        setSocketTimeout(tcp_->fd, config_.ack_timeout_s);

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(config_.tcp_port);
        if (inet_pton(AF_INET, config_.controller_ip.c_str(), &addr.sin_addr) != 1)
        {
            tcp_.reset();
            return Result<void>::failure(ErrorCode::kInvalidArgument, "controller_ip is not IPv4");
        }
        if (::connect(tcp_->fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
        {
            tcp_.reset();
            return Result<void>::failure(ErrorCode::kNotConnected,
                                         std::string("TCP :5604 connect failed: ") + std::strerror(errno));
        }
        return Result<void>::success();
    }

    void AgilebotRealtimeClient::tcpClose() noexcept
    {
        tcp_.reset();
        ack_buffer_.clear();
    }

    Result<void> AgilebotRealtimeClient::enterTrajectoryControl()
    {
        if (!connected_)
        {
            return Result<void>::failure(ErrorCode::kNotConnected, "call connect() first");
        }
        if (!config_.use_rpc)
        {
            if (tcp_ == nullptr)
            {
                if (auto tcp = tcpConnect(); !tcp)
                {
                    return tcp;
                }
            }
            in_trajectory_ = true;
            return Result<void>::success();
        }
        std::string response;
        if (auto st = rpc(kRpcEnterTrajectory, encodeRpcInt32Request(0), response); !st)
        {
            return st;
        }
        auto data = decodeUint64Response(response);
        if (!data)
        {
            return Result<void>::failure(data.code, std::move(data.message));
        }
        if (data.value != 0)
        {
            return Result<void>::failure(ErrorCode::kSessionNotReady,
                                         "enterTrajectoryControl returned " + std::to_string(data.value));
        }
        if (auto tcp = tcpConnect(); !tcp)
        {
            static_cast<void>(rpc(kRpcExitTrajectory, encodeRpcInt32Request(0), response));
            return tcp;
        }
        in_trajectory_ = true;
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::exitTrajectoryControl()
    {
        tcpClose();
        in_trajectory_ = false;
        if (!config_.use_rpc)
        {
            return Result<void>::success();
        }
        std::string response;
        auto st = rpc(kRpcExitTrajectory, encodeRpcInt32Request(0), response);
        if (!st)
        {
            return st;
        }
        auto data = decodeUint64Response(response);
        if (!data)
        {
            return Result<void>::failure(data.code, std::move(data.message));
        }
        if (data.value != 0)
        {
            return Result<void>::failure(ErrorCode::kProtocolError,
                                         "exitTrajectory returned " + std::to_string(data.value));
        }
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::bindFeedbackSocket()
    {
        udp_ = std::make_unique<UdpSocket>();
        udp_->fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (udp_->fd < 0)
        {
            udp_.reset();
            return Result<void>::failure(ErrorCode::kCommunicationError, "UDP socket() failed");
        }
        const int yes = 1;
        setsockopt(udp_->fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(config_.udp_port);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (::bind(udp_->fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0)
        {
            udp_.reset();
            return Result<void>::failure(ErrorCode::kCommunicationError,
                                         std::string("UDP bind :5605 failed: ") + std::strerror(errno));
        }
        const int flags = fcntl(udp_->fd, F_GETFL, 0);
        fcntl(udp_->fd, F_SETFL, flags | O_NONBLOCK);
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::subscribeJointStream()
    {
        if (auto bound = bindFeedbackSocket(); !bound)
        {
            return bound;
        }
        if (!config_.use_rpc)
        {
            subscribed_ = true;
            return Result<void>::success();
        }
        if (local_ip_.empty())
        {
            udp_.reset();
            return Result<void>::failure(ErrorCode::kSessionNotReady, "local IP unknown");
        }
        const std::string op = std::string("1 ") + local_ip_;
        std::string response;
        if (auto st = rpc(kRpcSubscribeJoint, encodeRpcStringRequest(op), response); !st)
        {
            udp_.reset();
            return st;
        }
        auto data = decodeUint64Response(response);
        if (!data || data.value != 0)
        {
            udp_.reset();
            return Result<void>::failure(ErrorCode::kProtocolError, "subscribeJointStream failed");
        }
        subscribed_ = true;
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::unsubscribeJointStream()
    {
        if (!subscribed_)
        {
            udp_.reset();
            return Result<void>::success();
        }
        subscribed_ = false;
        if (!config_.use_rpc)
        {
            udp_.reset();
            return Result<void>::success();
        }
        const std::string op = std::string("0 ") + local_ip_;
        std::string response;
        auto st = rpc(kRpcSubscribeJoint, encodeRpcStringRequest(op), response);
        udp_.reset();
        if (!st)
        {
            return st;
        }
        auto data = decodeUint64Response(response);
        if (!data || data.value != 0)
        {
            return Result<void>::failure(ErrorCode::kProtocolError, "unsubscribeJointStream failed");
        }
        return Result<void>::success();
    }

    Result<JointPosition> AgilebotRealtimeClient::getJointsFeedbackRad()
    {
        if (auto rpc_ok = requireRpc("getJointsFeedBack"); !rpc_ok)
        {
            return Result<JointPosition>::failure(rpc_ok.code, std::move(rpc_ok.message));
        }
        std::string response;
        if (auto st = rpc(kRpcGetJointsFeedback, encodeRpcInt32Request(1), response); !st)
        {
            return Result<JointPosition>::failure(st.code, std::move(st.message));
        }
        auto values = decodeDoubleListResponse(response);
        if (!values)
        {
            return Result<JointPosition>::failure(values.code, std::move(values.message));
        }
        if (values.value.size() < constants::kNumArmAxes)
        {
            return Result<JointPosition>::failure(ErrorCode::kProtocolError, "getJointsFeedBack returned < 6 values");
        }
        // :5600 getJointsFeedBack is degrees. TCP :5604 and UDP :5605 stay rad.
        JointPosition deg{};
        for (size_t i = 0; i < constants::kNumArmAxes; ++i)
        {
            deg[i] = values.value[i];
        }
        return Result<JointPosition>::success(degToRad(deg));
    }

    Result<void> AgilebotRealtimeClient::sendTcp(const std::string& payload, bool stop_prefix)
    {
        if (tcp_ == nullptr || tcp_->fd < 0)
        {
            return Result<void>::failure(ErrorCode::kNotConnected, "TCP :5604 is not connected");
        }
        return sendAll(tcp_->fd, frameTcp(payload, stop_prefix));
    }

    Result<std::string> AgilebotRealtimeClient::recvAckText()
    {
        if (tcp_ == nullptr || tcp_->fd < 0)
        {
            return Result<std::string>::failure(ErrorCode::kNotConnected, "TCP :5604 is not connected");
        }
        if (auto ack = popAck(ack_buffer_))
        {
            return Result<std::string>::success(std::move(*ack));
        }
        const auto deadline = Clock::now() + std::chrono::duration<double>(config_.ack_timeout_s);
        char buf[256];
        while (Clock::now() < deadline)
        {
            const auto left = std::chrono::duration<double>(deadline - Clock::now()).count();
            pollfd pfd{};
            pfd.fd = tcp_->fd;
            pfd.events = POLLIN;
            const int pr = ::poll(&pfd, 1, timeoutMs(left));
            if (pr == 0)
            {
                break;
            }
            if (pr < 0)
            {
                if (errno == EINTR)
                {
                    continue;
                }
                return Result<std::string>::failure(ErrorCode::kCommunicationError,
                                                    std::string("TCP poll failed: ") + std::strerror(errno));
            }
            const ssize_t n = ::recv(tcp_->fd, buf, sizeof(buf), 0);
            if (n == 0)
            {
                return Result<std::string>::failure(ErrorCode::kCommunicationError, "TCP closed while waiting for ACK");
            }
            if (n < 0)
            {
                if (errno == EINTR)
                {
                    continue;
                }
                if (errno == EAGAIN || errno == EWOULDBLOCK)
                {
                    continue;
                }
                return Result<std::string>::failure(ErrorCode::kCommunicationError,
                                                    std::string("TCP recv failed: ") + std::strerror(errno));
            }
            ack_buffer_.append(buf, static_cast<size_t>(n));
            if (auto ack = popAck(ack_buffer_))
            {
                return Result<std::string>::success(std::move(*ack));
            }
        }
        return Result<std::string>::failure(ErrorCode::kTimeout, "ACK timeout");
    }

    Result<void> RealtimeTransport::sendSegment(const std::vector<RealtimeCommand>& points)
    {
        if (points.empty())
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "empty TrajectorySegment");
        }
        for (const auto& cmd : points)
        {
            if (auto st = sendCommand(cmd); !st)
            {
                return st;
            }
        }
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::sendCommand(const RealtimeCommand& cmd)
    {
        return sendSegment(std::vector<RealtimeCommand>{cmd});
    }

    Result<void> AgilebotRealtimeClient::sendSegment(const std::vector<RealtimeCommand>& points)
    {
        if (points.empty())
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "empty TrajectorySegment");
        }
        return sendTcp(encodeTrajectorySegment(points, JointWireUnit::Radians), false);
    }

    Result<void> AgilebotRealtimeClient::sendStop()
    {
        if (tcp_ == nullptr || tcp_->fd < 0)
        {
            return Result<void>::success();
        }
        if (auto st = sendTcp(encodeStopSegment(), true); !st)
        {
            return st;
        }
        auto text = recvAckText();
        if (!text)
        {
            return Result<void>::failure(text.code, std::move(text.message));
        }
        const auto ack = parseAck(text.value);
        if (!ack.ok || !ack.is_stop)
        {
            return Result<void>::failure(ErrorCode::kProtocolError, "stop expected ACK, got " + text.value);
        }
        return Result<void>::success();
    }

    Result<void> AgilebotRealtimeClient::waitAck(std::uint32_t seq)
    {
        auto text = recvAckText();
        if (!text)
        {
            return Result<void>::failure(text.code, std::move(text.message));
        }
        const auto ack = parseAck(text.value);
        if (!ack.ok || ack.is_stop || ack.seq != seq)
        {
            return Result<void>::failure(ErrorCode::kProtocolError,
                                         "expected ACK" + std::to_string(seq) + ", got " + text.value);
        }
        return Result<void>::success();
    }

    Result<bool> AgilebotRealtimeClient::pollFeedback(JointFeedback& out)
    {
        if (udp_ == nullptr || udp_->fd < 0)
        {
            return Result<bool>::success(false);
        }
        char buf[2048];
        const ssize_t n = ::recv(udp_->fd, buf, sizeof(buf), 0);
        if (n < 0)
        {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
            {
                return Result<bool>::success(false);
            }
            return Result<bool>::failure(ErrorCode::kCommunicationError,
                                         std::string("UDP recv failed: ") + std::strerror(errno));
        }
        if (n == 0)
        {
            return Result<bool>::success(false);
        }
        auto fb = decodeFeedback(std::string_view(buf, static_cast<size_t>(n)), JointWireUnit::Radians);
        if (!fb)
        {
            return Result<bool>::failure(fb.code, std::move(fb.message));
        }
        out = std::move(fb.value);
        return Result<bool>::success(true);
    }

}  // namespace microi_mpc::transport
