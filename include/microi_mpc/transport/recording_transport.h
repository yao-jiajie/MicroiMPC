/*
 * microi_mpc - In-process RealtimeTransport for dry-run / tests
 */

#pragma once

#include <cstdint>
#include <vector>

#include "microi_mpc/error.h"
#include "microi_mpc/transport/agilebot_client.h"

namespace microi_mpc::transport
{

    /// Records commands and ACKs in memory. Same type the RT loop talks to
    /// on the cabinet; no sockets and no Python on the wire.
    class RecordingTransport : public RealtimeTransport
    {
       public:
        std::vector<RealtimeCommand> sent;
        /// Point count of each accepted sendSegment(), so a test can tell 16
        /// points in one segment from 16 segments of one point.
        std::vector<int> segment_sizes;
        /// Every seq waitAck() was asked about. The last fragment must not
        /// appear here.
        std::vector<std::uint32_t> acks;
        int stops = 0;
        /// If >= 0, waitAck() fails once this seq is requested.
        int fail_ack_at = -1;
        /// If true, sendCommand() fails before recording the point.
        bool fail_send = false;

        [[nodiscard]] Result<void> sendCommand(const RealtimeCommand &cmd) override
        {
            if (fail_send)
            {
                return Result<void>::failure(ErrorCode::kCommunicationError, "send failed");
            }
            sent.push_back(cmd);
            return Result<void>::success();
        }

        [[nodiscard]] Result<void> sendSegment(const std::vector<RealtimeCommand> &points) override
        {
            if (auto st = RealtimeTransport::sendSegment(points); !st)
            {
                return st;
            }
            segment_sizes.push_back(static_cast<int>(points.size()));
            return Result<void>::success();
        }

        [[nodiscard]] Result<void> sendStop() override
        {
            ++stops;
            return Result<void>::success();
        }

        [[nodiscard]] Result<void> waitAck(std::uint32_t seq) override
        {
            acks.push_back(seq);
            if (fail_ack_at >= 0 && static_cast<int>(seq) == fail_ack_at)
            {
                return Result<void>::failure(ErrorCode::kTimeout, "ACK lost");
            }
            return Result<void>::success();
        }

        [[nodiscard]] Result<bool> pollFeedback(JointFeedback &) override { return Result<bool>::success(false); }
    };

}  // namespace microi_mpc::transport
