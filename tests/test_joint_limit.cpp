#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/robot_model/joint_limit.h"

using microi_mpc::robot_model::firstOutsideAxis;
using microi_mpc::robot_model::getJbtC12aDefaultLimits;
using microi_mpc::robot_model::positionBoxMessage;

namespace
{
    microi_mpc::JointPosition zeroPose()
    {
        microi_mpc::JointPosition q{};
        return q;
    }
}  // namespace

TEST(JointLimit, InsideBoxYieldsNoOffendingAxis)
{
    const auto limit = getJbtC12aDefaultLimits();
    EXPECT_EQ(firstOutsideAxis(limit, zeroPose()), -1);
}

TEST(JointLimit, ReportsTheFirstOffendingAxis)
{
    const auto limit = getJbtC12aDefaultLimits();

    auto below = zeroPose();
    below[2] = limit.position_min[2] - 0.1;
    EXPECT_EQ(firstOutsideAxis(limit, below), 2);

    auto above = zeroPose();
    above[0] = limit.position_max[0] + 0.1;
    above[1] = limit.position_max[1] + 0.1;  // must report axis 0, not 1
    EXPECT_EQ(firstOutsideAxis(limit, above), 0);
}

TEST(JointLimit, NonFiniteValueCountsAsOutside)
{
    const auto limit = getJbtC12aDefaultLimits();

    auto nan = zeroPose();
    nan[3] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(firstOutsideAxis(limit, nan), 3);

    auto inf = zeroPose();
    inf[5] = std::numeric_limits<double>::infinity();
    EXPECT_EQ(firstOutsideAxis(limit, inf), 5);
}

TEST(JointLimit, PositionBoxMessageNamesAxisValueAndBox)
{
    const auto limit = getJbtC12aDefaultLimits();
    auto q = zeroPose();
    q[2] = limit.position_max[2] + 0.25;

    const std::string msg = positionBoxMessage("goal is outside the position box", limit, q);
    EXPECT_NE(msg.find("joint 3"), std::string::npos) << msg;
    EXPECT_NE(msg.find("outside ["), std::string::npos) << msg;

    // A pose inside the box returns the prefix unchanged.
    EXPECT_EQ(positionBoxMessage("prefix", limit, zeroPose()), "prefix");
}
