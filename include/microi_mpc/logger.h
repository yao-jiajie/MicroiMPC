/*
 * microi_mpc - Simple Header-Only Logger
 * Copyright (c) 2026 Micro-I
 *
 * Follows the microi_ruckig (MIR) logger: a thread-safe singleton that writes
 * "[timestamp] [MICROI_MPC] [LEVEL] message" to the console and/or a daily
 * log file, with printf-style format strings and repeat suppression.
 *
 * Differences from MIR, on purpose:
 *   - level and log directory are set through the API only (no env vars);
 *   - macros are MIS_LOG_* so both headers can coexist in one translation
 *     unit without redefinition.
 *
 * Discipline: the logger is for cold paths (configure / load / error reports)
 * and tools. The 1 ms / 16 ms hot path must stay silent; per-window telemetry
 * goes through SegmentDiagnostics, not through this logger.
 */

#pragma once

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>

namespace microi_mpc
{

    /** @brief Minimum severity level for log output. */
    enum class LogLevel
    {
        ERROR = 0,  ///< Errors only
        WARN = 1,   ///< Warnings and above
        INFO = 2,   ///< Info and above (default)
        DEBUG = 3,  ///< Debug and above
        OFF = 4     ///< Disable all logging
    };

    /**
     * @brief Thread-safe singleton logger with console and daily-file output.
     *
     * Configure with setLevel() / setLogDirectory() / enableConsoleOutput();
     * the defaults match MIR (INFO, console on, daily file in
     * ./microi_mpc_logs/).
     */
    class Logger
    {
       public:
        /** @brief Access the global logger instance. */
        static Logger& getInstance()
        {
            static Logger instance;
            return instance;
        }

        /** @brief Set minimum log level (messages below it are suppressed). */
        void setLevel(LogLevel level)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            current_level_ = level;
        }

        /** @brief Append logs to a specific file (replaces previous file target). */
        void setOutputFile(const std::string& filename)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closeOutputFileUnlocked();
            if (filename.empty())
            {
                return;
            }
            file_stream_.open(filename, std::ios::app);
        }

        /** @brief Close the active log file stream, if any. */
        void closeOutputFile()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closeOutputFileUnlocked();
        }

        /** @brief Set log directory and open today's daily log file. */
        void setLogDirectory(const std::string& dir_path)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const std::filesystem::path dir =
                dir_path.empty() ? std::filesystem::path(".") : std::filesystem::path(dir_path);
            const std::filesystem::path daily_filename = dir / ("microi_mpc_" + getCurrentDateString() + ".log");
            setDailyLogFileUnlocked(daily_filename.string());
        }

        /** @brief Enable or disable console logging. */
        void enableConsoleOutput(bool enable)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            console_output_ = enable;
        }

        /** @brief Collapse consecutive identical messages (see @c setMaxRepeats). */
        void enableSuppressRepeats(bool enable)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            suppress_repeats_ = enable;
        }

        /** @brief Max identical consecutive messages before emitting a repeat summary. */
        void setMaxRepeats(int max_repeats)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            max_repeats_ = max_repeats;
        }

        /** @brief Log at DEBUG level (printf-style format). */
        template <typename... Args>
        void debug(const std::string& format, Args... args)
        {
            log(LogLevel::DEBUG, format, args...);
        }

        /** @brief Log at INFO level (printf-style format). */
        template <typename... Args>
        void info(const std::string& format, Args... args)
        {
            log(LogLevel::INFO, format, args...);
        }

        /** @brief Log at WARN level (printf-style format). */
        template <typename... Args>
        void warn(const std::string& format, Args... args)
        {
            log(LogLevel::WARN, format, args...);
        }

        /** @brief Log at ERROR level (printf-style format). */
        template <typename... Args>
        void error(const std::string& format, Args... args)
        {
            log(LogLevel::ERROR, format, args...);
        }

        ~Logger()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closeOutputFileUnlocked();
        }

       private:
        Logger() { setDailyLogFileUnlocked(defaultDailyFilename()); }

        Logger(const Logger&) = delete;
        Logger& operator=(const Logger&) = delete;

        template <typename... Args>
        void log(LogLevel level, const std::string& format, Args... args)
        {
            if (current_level_ == LogLevel::OFF || level > current_level_)
            {
                return;
            }

            std::lock_guard<std::mutex> lock(mutex_);

            std::string message;
            if constexpr (sizeof...(Args) > 0)
            {
                char buffer[1024];
                std::snprintf(buffer, sizeof(buffer), format.c_str(), args...);
                message = std::string(buffer);
            }
            else
            {
                message = format;
            }

            if (suppress_repeats_)
            {
                if (message == last_message_)
                {
                    ++repeat_count_;
                    if (repeat_count_ <= max_repeats_)
                    {
                        return;
                    }
                    if (repeat_count_ == max_repeats_ + 1)
                    {
                        message = "(last message repeated " + std::to_string(repeat_count_ - 1) + " times)";
                        repeat_count_ = 0;
                        last_message_.clear();
                    }
                    else
                    {
                        return;
                    }
                }
                else
                {
                    if (repeat_count_ > 0)
                    {
                        outputMessage("(previous message repeated " + std::to_string(repeat_count_) + " times)");
                        repeat_count_ = 0;
                    }
                    last_message_ = message;
                }
            }

            const std::string log_line =
                "[" + getCurrentTimestamp() + "] [MICROI_MPC] [" + levelToString(level) + "] " + message;
            outputMessage(log_line);
        }

        void outputMessage(const std::string& log_line)
        {
            if (console_output_)
            {
                std::cout << log_line << std::endl;
            }
            if (file_stream_.is_open())
            {
                file_stream_ << log_line << std::endl;
                file_stream_.flush();
            }
        }

        static std::string levelToString(LogLevel level)
        {
            switch (level)
            {
                case LogLevel::DEBUG:
                    return "DEBUG";
                case LogLevel::INFO:
                    return "INFO";
                case LogLevel::WARN:
                    return "WARN";
                case LogLevel::ERROR:
                    return "ERROR";
                default:
                    return "UNKNOWN";
            }
        }

        static std::string getCurrentTimestamp()
        {
            const auto now = std::chrono::system_clock::now();
            const auto t = std::chrono::system_clock::to_time_t(now);
            std::ostringstream oss;
            oss << std::put_time(std::localtime(&t), "%Y-%m-%d %H:%M:%S");
            return oss.str();
        }

        static std::string getCurrentDateString()
        {
            const auto now = std::chrono::system_clock::now();
            const auto t = std::chrono::system_clock::to_time_t(now);
            std::ostringstream oss;
            oss << std::put_time(std::localtime(&t), "%Y-%m-%d");
            return oss.str();
        }

        static std::string defaultDailyFilename()
        {
            const std::filesystem::path dir("./microi_mpc_logs");
            return (dir / ("microi_mpc_" + getCurrentDateString() + ".log")).string();
        }

        void closeOutputFileUnlocked()
        {
            if (file_stream_.is_open())
            {
                file_stream_.close();
            }
            file_stream_.clear();
        }

        void setDailyLogFileUnlocked(const std::string& filename)
        {
            closeOutputFileUnlocked();

            const std::filesystem::path log_path(filename);
            const auto parent_path = log_path.parent_path();
            if (!parent_path.empty())
            {
                std::filesystem::create_directories(parent_path);
            }

            file_stream_.open(filename, std::ios::app);
            if (!file_stream_.is_open())
            {
                file_stream_.clear();
                file_stream_.open(defaultDailyFilename(), std::ios::app);
            }
        }

        mutable std::mutex mutex_;
        LogLevel current_level_ = LogLevel::INFO;
        std::ofstream file_stream_;
        bool console_output_ = true;

        bool suppress_repeats_ = false;
        int max_repeats_ = 10;
        std::string last_message_;
        int repeat_count_ = 0;
    };

}  // namespace microi_mpc

/** @brief Log a debug message through the global logger. */
#define MIS_LOG_DEBUG(msg, ...) microi_mpc::Logger::getInstance().debug(msg, ##__VA_ARGS__)
/** @brief Log an info message through the global logger. */
#define MIS_LOG_INFO(msg, ...) microi_mpc::Logger::getInstance().info(msg, ##__VA_ARGS__)
/** @brief Log a warning message through the global logger. */
#define MIS_LOG_WARN(msg, ...) microi_mpc::Logger::getInstance().warn(msg, ##__VA_ARGS__)
/** @brief Log an error message through the global logger. */
#define MIS_LOG_ERROR(msg, ...) microi_mpc::Logger::getInstance().error(msg, ##__VA_ARGS__)
