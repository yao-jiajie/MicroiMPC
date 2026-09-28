#include "microi_mpc/collision/dynamic_obstacles.h"

#include <algorithm>
#include <utility>

namespace microi_mpc::collision
{

    namespace
    {
        bool poseIsFinite(const mora::SE3 &tf) { return tf.matrix().allFinite(); }
    }  // namespace

    DynamicObstacleMailbox::DynamicObstacleMailbox(std::vector<std::string> registered_ids)
        : registered_ids_(std::move(registered_ids))
    {
        std::sort(registered_ids_.begin(), registered_ids_.end());
    }

    bool DynamicObstacleMailbox::validate(const DynamicObstacleFrame &frame, DynamicFrameRejectReason *reason) const
    {
        if (frame.size > kMaxDynamicObstacles)
        {
            *reason = DynamicFrameRejectReason::SizeExceedsLimit;
            return false;
        }
        if (frame.size != registered_ids_.size())
        {
            *reason = DynamicFrameRejectReason::SizeMismatch;
            return false;
        }
        std::array<std::string, kMaxDynamicObstacles> seen{};
        for (std::size_t i = 0; i < frame.size; ++i)
        {
            const std::string &id = frame.poses[i].device_id;
            if (!std::binary_search(registered_ids_.begin(), registered_ids_.end(), id))
            {
                *reason = DynamicFrameRejectReason::UnknownOrMissingDevice;
                return false;
            }
            for (std::size_t j = 0; j < i; ++j)
            {
                if (seen[j] == id)
                {
                    *reason = DynamicFrameRejectReason::DuplicateDeviceId;
                    return false;
                }
            }
            seen[i] = id;
            if (!poseIsFinite(frame.poses[i].tf_world_obstacle) ||
                !frame.poses[i].linear_velocity_world.allFinite() ||
                !frame.poses[i].angular_velocity_world.allFinite())
            {
                *reason = DynamicFrameRejectReason::NonFinitePose;
                return false;
            }
            if (!frame.poses[i].has_twist)
            {
                *reason = DynamicFrameRejectReason::MissingTwist;
                return false;
            }
        }
        return true;
    }

    bool DynamicObstacleMailbox::registerObstacle(const std::string &id)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (registered_ids_.size() >= kMaxDynamicObstacles ||
            std::binary_search(registered_ids_.begin(), registered_ids_.end(), id))
        {
            return false;
        }
        registered_ids_.push_back(id);
        std::sort(registered_ids_.begin(), registered_ids_.end());
        return true;
    }

    DynamicFrameRejectReason DynamicObstacleMailbox::submit(const DynamicObstacleFrame &frame)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++diag_.submitted;

        DynamicFrameRejectReason reason = DynamicFrameRejectReason::None;
        if (!validate(frame, &reason))
        {
            ++diag_.rejected_by_reason[static_cast<size_t>(reason)];
            return reason;
        }
        if (frame.sequence <= last_accepted_sequence_)
        {
            reason = DynamicFrameRejectReason::SequenceRegression;
            ++diag_.rejected_by_reason[static_cast<size_t>(reason)];
            return reason;
        }
        if (last_accepted_sequence_ != 0 && frame.source_time <= last_accepted_time_)
        {
            reason = DynamicFrameRejectReason::TimeRegression;
            ++diag_.rejected_by_reason[static_cast<size_t>(reason)];
            return reason;
        }

        if (slot_.pending)
        {
            ++diag_.dropped;
        }
        slot_.frame = frame;
        slot_.pending = true;
        last_accepted_sequence_ = frame.sequence;
        last_accepted_time_ = frame.source_time;
        ++diag_.accepted;
        return DynamicFrameRejectReason::None;
    }

    bool DynamicObstacleMailbox::drain(DynamicObstacleFrame *out)
    {
        if (out == nullptr)
        {
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (!slot_.pending)
        {
            return false;
        }
        *out = slot_.frame;
        slot_.pending = false;
        ++diag_.applied;
        diag_.last_applied_sequence = out->sequence;
        diag_.last_frame_age_s =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - out->source_time).count();
        return true;
    }

    DynamicObstacleDiagnostics DynamicObstacleMailbox::diagnostics() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return diag_;
    }

}  // namespace microi_mpc::collision
