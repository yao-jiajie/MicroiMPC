#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "microi_mpc/logger.h"

using microi_mpc::LogLevel;
using microi_mpc::Logger;

namespace
{
    std::string readFile(const std::string &path)
    {
        std::ifstream in(path);
        std::stringstream buf;
        buf << in.rdbuf();
        return buf.str();
    }
}  // namespace

TEST(Logger, FormatsLevelTagAndMessage)
{
    namespace fs = std::filesystem;
    const fs::path tmp = fs::temp_directory_path() / "microi_mpc_logger_test.log";
    fs::remove(tmp);

    auto &log = Logger::getInstance();
    log.enableConsoleOutput(false);
    log.setOutputFile(tmp.string());
    log.setLevel(LogLevel::INFO);
    MIS_LOG_INFO("piece count %d vs %d", 32, 2);
    MIS_LOG_ERROR("fatal %s", "boom");
    log.closeOutputFile();

    const std::string content = readFile(tmp.string());
    fs::remove(tmp);
    EXPECT_NE(content.find("[MICROI_MPC] [INFO] piece count 32 vs 2"), std::string::npos) << content;
    EXPECT_NE(content.find("[MICROI_MPC] [ERROR] fatal boom"), std::string::npos) << content;
    log.enableConsoleOutput(true);
}

TEST(Logger, LevelGateSuppressesMessages)
{
    namespace fs = std::filesystem;
    const fs::path tmp = fs::temp_directory_path() / "microi_mpc_logger_gate.log";
    fs::remove(tmp);

    auto &log = Logger::getInstance();
    log.enableConsoleOutput(false);
    log.setOutputFile(tmp.string());
    log.setLevel(LogLevel::OFF);
    MIS_LOG_INFO("must not appear");
    log.setLevel(LogLevel::ERROR);
    MIS_LOG_WARN("warn must not appear");
    MIS_LOG_ERROR("error appears");
    log.closeOutputFile();

    const std::string content = readFile(tmp.string());
    fs::remove(tmp);
    EXPECT_EQ(content.find("must not appear"), std::string::npos) << content;
    EXPECT_NE(content.find("error appears"), std::string::npos) << content;
    log.enableConsoleOutput(true);
}

TEST(Logger, RepeatSuppressionCollapsesConsecutiveMessages)
{
    namespace fs = std::filesystem;
    const fs::path tmp = fs::temp_directory_path() / "microi_mpc_logger_repeat.log";
    fs::remove(tmp);

    auto &log = Logger::getInstance();
    log.enableConsoleOutput(false);
    log.setOutputFile(tmp.string());
    log.setLevel(LogLevel::INFO);
    log.setMaxRepeats(3);
    log.enableSuppressRepeats(true);
    for (int i = 0; i < 5; ++i)
    {
        MIS_LOG_INFO("repeat me");
    }
    MIS_LOG_INFO("then different");
    log.closeOutputFile();

    const std::string content = readFile(tmp.string());
    fs::remove(tmp);
    log.enableSuppressRepeats(false);
    log.setMaxRepeats(10);
    log.enableConsoleOutput(true);
    EXPECT_NE(content.find("[INFO] repeat me"), std::string::npos) << content;
    EXPECT_EQ(content.find("[INFO] repeat me"), content.rfind("[INFO] repeat me")) << content;
    EXPECT_NE(content.find("(last message repeated 3 times)"), std::string::npos) << content;
    EXPECT_EQ(content.find("(previous message repeated"), std::string::npos) << content;
    EXPECT_NE(content.find("[INFO] then different"), std::string::npos) << content;
}
