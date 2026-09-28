/*
 * microi_mpc - Dynamic obstacle mailbox unit tests
 *
 * Contract from docs/roadmap.md §7.3: latest-only SPSC mailbox, every frame
 * covers the registry exactly once, strict validation, drops counted.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <string>

#include "microi_mpc/collision/dynamic_obstacles.h"

using microi_mpc::collision::DynamicFrameRejectReason;
using microi_mpc::collision::DynamicObstacleFrame;
using microi_mpc::collision::DynamicObstacleMailbox;
using microi_mpc::collision::kMaxDynamicObstacles;

namespace
{

    DynamicObstacleFrame makeFrame(std::uint64_t seq, std::initializer_list<const char *> ids, double y)
    {
        DynamicObstacleFrame f;
        f.sequence = seq;
        f.source_time = std::chrono::steady_clock::now();
        f.size = ids.size();
        size_t i = 0;
        for (const char *id : ids)
        {
            f.poses[i].device_id = id;
            auto tf = mora::SE3::Identity();
            tf(1, 3) = y;
            f.poses[i].tf_world_obstacle = tf;
            f.poses[i].has_twist = true;
            ++i;
        }
        return f;
    }

}  // namespace

TEST(DynamicObstacleMailbox, AcceptsExactRegistryCoverage)
{
    DynamicObstacleMailbox box({"device_a", "device_b"});
    EXPECT_EQ(box.submit(makeFrame(1, {"device_b", "device_a"}, 0.1)), DynamicFrameRejectReason::None);

    DynamicObstacleFrame out;
    ASSERT_TRUE(box.drain(&out));
    EXPECT_EQ(out.sequence, 1u);
    EXPECT_EQ(out.size, 2u);
    EXPECT_FALSE(box.drain(&out));  // consumed
    const auto diag = box.diagnostics();
    EXPECT_EQ(diag.submitted, 1u);
    EXPECT_EQ(diag.accepted, 1u);
    EXPECT_EQ(diag.applied, 1u);
    EXPECT_EQ(diag.last_applied_sequence, 1u);
}

TEST(DynamicObstacleMailbox, RejectsBadFramesAndKeepsState)
{
    DynamicObstacleMailbox box({"device_a", "device_b"});
    EXPECT_EQ(box.submit(makeFrame(1, {"device_a"}, 0.0)), DynamicFrameRejectReason::SizeMismatch);
    EXPECT_EQ(box.submit(makeFrame(1, {"device_a", "device_c"}, 0.0)),
              DynamicFrameRejectReason::UnknownOrMissingDevice);
    EXPECT_EQ(box.submit(makeFrame(1, {"device_a", "device_a"}, 0.0)), DynamicFrameRejectReason::DuplicateDeviceId);

    DynamicObstacleFrame bad = makeFrame(1, {"device_a", "device_b"}, 0.0);
    bad.poses[1].tf_world_obstacle(0, 0) = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(box.submit(bad), DynamicFrameRejectReason::NonFinitePose);

    EXPECT_EQ(box.submit(makeFrame(5, {"device_a", "device_b"}, 0.1)), DynamicFrameRejectReason::None);
    EXPECT_EQ(box.submit(makeFrame(5, {"device_a", "device_b"}, 0.2)), DynamicFrameRejectReason::SequenceRegression);

    DynamicObstacleFrame back_in_time = makeFrame(6, {"device_a", "device_b"}, 0.2);
    back_in_time.source_time -= std::chrono::seconds(5);
    EXPECT_EQ(box.submit(back_in_time), DynamicFrameRejectReason::TimeRegression);

    const auto diag = box.diagnostics();
    EXPECT_EQ(diag.accepted, 1u);
    EXPECT_EQ(diag.rejected(), 6u);
}

TEST(DynamicObstacleMailbox, DropsOlderPendingFrameAndCounts)
{
    DynamicObstacleMailbox box({"device_a"});
    EXPECT_EQ(box.submit(makeFrame(1, {"device_a"}, 0.0)), DynamicFrameRejectReason::None);
    EXPECT_EQ(box.submit(makeFrame(2, {"device_a"}, 0.5)), DynamicFrameRejectReason::None);  // overwrites

    DynamicObstacleFrame out;
    ASSERT_TRUE(box.drain(&out));
    EXPECT_EQ(out.sequence, 2u);  // only the newest survives
    EXPECT_FALSE(box.drain(&out));
    const auto diag = box.diagnostics();
    EXPECT_EQ(diag.dropped, 1u);
}

TEST(DynamicObstacleMailbox, SizeCapHolds)
{
    DynamicObstacleMailbox box({"a", "b", "c", "d"});
    DynamicObstacleFrame f;
    f.sequence = 1;
    f.source_time = std::chrono::steady_clock::now();
    f.size = kMaxDynamicObstacles + 1;
    EXPECT_EQ(box.submit(f), DynamicFrameRejectReason::SizeExceedsLimit);
}
