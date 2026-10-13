/*
 * microi_mpc - Dynamic obstacle frames (pose-mailbox contract)
 *
 * Caller slow thread (default 5 Hz) produces one DynamicObstacleFrame per
 * tick: world poses and optional world twists for every registered dynamic
 * device, each exactly once.
 * The mailbox is single-producer / single-consumer and latest-only: the fast
 * thread drains the newest frame at the start of a playback window, applies
 * it with SetTransform, and re-queries. Older frames are dropped, not queued.
 *
 * The contract is "pose mailbox, fixed shapes" (docs/roadmap.md §7): the
 * number of dynamic devices and their shapes are fixed at scene load, only
 * their world poses change. Point-cloud backends that swap topology are a
 * later version and will reuse the same consume semantics.
 *
 * No dynamic allocation happens on the fast path: drain() copies one small
 * struct. submit() runs on the slow thread and may validate freely.
 */

#pragma once

#include <mora/common/types.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace microi_mpc::collision
{

    /// Hard cap on dynamic devices per frame (roadmap §7.3: >= 4).
    constexpr size_t kMaxDynamicObstacles = 4;

    /// One registered dynamic device and its desired world pose.
    struct DynamicObstaclePose
    {
        /// Scene device id (config.json key), stable across the run.
        std::string device_id;
        mora::SE3 tf_world_obstacle = mora::SE3::Identity();
        /// World twist at tf_world_obstacle.translation(); zero preserves static callers.
        mora::Vector3 linear_velocity_world = mora::Vector3::Zero();
        mora::Vector3 angular_velocity_world = mora::Vector3::Zero();
        bool has_twist = false;
    };

    /// One tick from the slow thread: every registered device exactly once.
    struct DynamicObstacleFrame
    {
        std::uint64_t sequence = 0;
        std::chrono::steady_clock::time_point source_time{};
        std::array<DynamicObstaclePose, kMaxDynamicObstacles> poses{};
        std::size_t size = 0;
    };

    /// Why a submitted frame was rejected.
    enum class DynamicFrameRejectReason : std::uint8_t
    {
        None = 0,
        /// size exceeds kMaxDynamicObstacles.
        SizeExceedsLimit,
        /// size does not match the registered device count.
        SizeMismatch,
        /// a device id is not in the registry, or a registered id is missing.
        UnknownOrMissingDevice,
        /// the same device id appears twice in one frame.
        DuplicateDeviceId,
        /// a pose contains NaN or infinity.
        NonFinitePose,
        /// A dynamic pose did not provide an explicit world twist.
        MissingTwist,
        /// sequence is not strictly greater than the last accepted one.
        SequenceRegression,
        /// source_time is not strictly greater than the last accepted one.
        TimeRegression,
        Count
    };

    /// Counters for the whole mailbox lifetime. Readable from either thread.
    struct DynamicObstacleDiagnostics
    {
        std::uint64_t submitted = 0;
        std::uint64_t accepted = 0;
        std::uint64_t dropped = 0;  // overwritten by a newer frame before drain
        std::uint64_t applied = 0;  // drained by the fast thread
        std::array<std::uint64_t, static_cast<size_t>(DynamicFrameRejectReason::Count)> rejected_by_reason{};
        std::uint64_t last_applied_sequence = 0;
        /// Age of the last applied frame at application time [s].
        double last_frame_age_s = 0.0;

        [[nodiscard]] std::uint64_t rejected() const noexcept
        {
            std::uint64_t total = 0;
            for (const auto v : rejected_by_reason)
            {
                total += v;
            }
            return total;
        }
    };

    /// SPSC latest-only mailbox. The registry is the set of device ids that
    /// may appear in frames; every accepted frame must cover it exactly.
    class DynamicObstacleMailbox
    {
       public:
        /// Registry ids are copied. Call registerObstacle() only from the slow
        /// thread and before any frame is submitted.
        explicit DynamicObstacleMailbox(std::vector<std::string> registered_ids);

        /// Add one synthetic obstacle id (box / sphere) to the registry.
        /// False when the id already exists or the cap is reached.
        bool registerObstacle(const std::string &id);

        /// Slow thread: validate and store the newest frame. On rejection the
        /// mailbox state is unchanged.
        DynamicFrameRejectReason submit(const DynamicObstacleFrame &frame);

        /// Fast thread: copy out the newest unconsumed frame. Returns false
        /// when nothing new is pending. No allocation.
        bool drain(DynamicObstacleFrame *out);

        /// Snapshot of the counters, copied under the mailbox mutex.
        [[nodiscard]] DynamicObstacleDiagnostics diagnostics() const;

       private:
        struct Slot
        {
            bool pending = false;
            DynamicObstacleFrame frame{};
        };

        bool validate(const DynamicObstacleFrame &frame, DynamicFrameRejectReason *reason) const;

        std::vector<std::string> registered_ids_;
        mutable std::mutex mutex_;
        Slot slot_;
        std::uint64_t last_accepted_sequence_ = 0;
        std::chrono::steady_clock::time_point last_accepted_time_{};
        DynamicObstacleDiagnostics diag_;
    };

}  // namespace microi_mpc::collision
