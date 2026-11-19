#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>

#include "microi_mpc/robot_model/jbt_c12a_limits.h"
#include "microi_mpc/robot_model/robot_model_adapter.h"

namespace
{
    namespace fs = std::filesystem;
    const fs::path kSourceUrdf = fs::path(MICROI_MPC_SOURCE_DIR) /
        "assets/machine_2042522135246671872/device_2042522135309586432/robot_link.urdf";

    struct DifferentLimitsUrdf
    {
        fs::path directory = fs::temp_directory_path() /
            ("microimpc-model-limits-" + std::to_string(
                std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::path file = directory / "robot_link.urdf";
        DifferentLimitsUrdf()
        {
            std::ifstream input(kSourceUrdf);
            std::stringstream stream;
            stream << input.rdbuf();
            std::string source = stream.str(), absolute;
            const std::regex filenames(R"re(filename="([^"]+)")re");
            std::size_t previous = 0;
            for (std::sregex_iterator it(source.begin(), source.end(), filenames), end; it != end; ++it)
            {
                const auto &match = *it;
                absolute.append(source, previous, match.position() - previous);
                absolute += "filename=\"" + (kSourceUrdf.parent_path() / match[1].str()).string() + "\"";
                previous = match.position() + match.length();
            }
            absolute.append(source, previous, source.size() - previous);
            const std::string updated = std::regex_replace(absolute, std::regex("<limit [^>]+/>") ,
                "<limit lower=\"-0.75\" upper=\"0.85\" effort=\"100\" velocity=\"0.5\" acceleration=\"1.25\" jerk=\"3.5\" />");
            fs::create_directories(directory);
            std::ofstream(file) << updated;
        }
        ~DifferentLimitsUrdf()
        {
            std::error_code error;
            fs::remove_all(directory, error);
        }
    };
}

TEST(RobotModelLimits, LoadingUrdfImportsItsPositionAndDerivativeLimits)
{
    DifferentLimitsUrdf fixture;
    microi_mpc::robot_model::RobotModelAdapter adapter;
    ASSERT_TRUE(adapter.loadFromUrdf(fixture.file.string()));
    ASSERT_EQ(adapter.dof(), 6u);
    const auto &limits = adapter.jointLimit();
    ASSERT_EQ(limits.dof, adapter.dof());
    for (std::size_t axis = 0; axis < limits.dof; ++axis)
    {
        EXPECT_DOUBLE_EQ(limits.position_min[axis], -.75);
        EXPECT_DOUBLE_EQ(limits.position_max[axis], .85);
        EXPECT_DOUBLE_EQ(limits.velocity_max[axis], .5);
        EXPECT_DOUBLE_EQ(limits.acceleration_max[axis], 1.25);
        EXPECT_DOUBLE_EQ(limits.jerk_max[axis], 3.5);
    }
}

TEST(RobotModelLimits, ReloadDoesNotRetainAnImplicitDifferentRobotBox)
{
    DifferentLimitsUrdf fixture;
    microi_mpc::robot_model::RobotModelAdapter adapter;
    ASSERT_TRUE(adapter.loadFromUrdf(fixture.file.string()));
    ASSERT_TRUE(adapter.loadFromUrdf(kSourceUrdf.string()));
    EXPECT_DOUBLE_EQ(adapter.jointLimit().velocity_max[0], 2.0);
    EXPECT_DOUBLE_EQ(adapter.jointLimit().jerk_max[0], 60.0);
}

TEST(RobotModelLimits, MatchingExplicitOverrideRemainsExplicit)
{
    DifferentLimitsUrdf fixture;
    microi_mpc::robot_model::RobotModelAdapter adapter;
    auto limits = microi_mpc::robot_model::getJbtC12aDefaultLimits();
    limits.velocity_max[0] = .321;
    adapter.setJointLimit(limits);
    ASSERT_TRUE(adapter.loadFromUrdf(fixture.file.string()));
    EXPECT_DOUBLE_EQ(adapter.jointLimit().velocity_max[0], .321);
    EXPECT_DOUBLE_EQ(adapter.jointLimit().position_max[0], limits.position_max[0]);
}

TEST(RobotModelLimits, DualModelConcatenatesEachLoadedArmsLimits)
{
    DifferentLimitsUrdf fixture;
    microi_mpc::robot_model::RobotModelAdapter adapter;
    ASSERT_TRUE(adapter.loadDualFromUrdf(fixture.file.string(), kSourceUrdf.string()));
    ASSERT_EQ(adapter.dof(), 12u);
    ASSERT_EQ(adapter.jointLimit().dof, 12u);
    EXPECT_DOUBLE_EQ(adapter.jointLimit().velocity_max[0], .5);
    EXPECT_DOUBLE_EQ(adapter.jointLimit().velocity_max[6], 2.0);
    EXPECT_DOUBLE_EQ(adapter.jointLimit().jerk_max[0], 3.5);
    EXPECT_DOUBLE_EQ(adapter.jointLimit().jerk_max[6], 60.0);
}
