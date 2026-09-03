/*
 * microi_mpc - Error codes and Result type
 */

#pragma once

#include <cstdint>
#include <string>

namespace microi_mpc
{

    /// Error codes for microi_mpc operations.
    enum class ErrorCode : std::int32_t
    {
        kOk = 0,
        kInvalidArgument,
        kNotConnected,
        kTimeout,
        kCommunicationError,
        kProtocolError,
        kSessionNotReady,
        kSolverFailed,
        kInfeasible,
        kLimitViolation,
        kModelError,
        kUnknownError
    };

    /// Return human-readable name for error code.
    [[nodiscard]] const char *errorCodeToString(ErrorCode code) noexcept;

    /// Lightweight result type for operations that may fail.
    template <typename T>
    struct Result
    {
        ErrorCode code = ErrorCode::kOk;
        T value{};
        std::string message;

        [[nodiscard]] bool ok() const noexcept { return code == ErrorCode::kOk; }
        explicit operator bool() const noexcept { return ok(); }

        static Result success(T v) { return {ErrorCode::kOk, std::move(v), {}}; }
        static Result failure(ErrorCode c, std::string msg = {}) { return {c, T{}, std::move(msg)}; }
    };

    /// Result specialization for void.
    template <>
    struct Result<void>
    {
        ErrorCode code = ErrorCode::kOk;
        std::string message;

        [[nodiscard]] bool ok() const noexcept { return code == ErrorCode::kOk; }
        explicit operator bool() const noexcept { return ok(); }

        static Result success() { return {ErrorCode::kOk, {}}; }
        static Result failure(ErrorCode c, std::string msg = {}) { return {c, std::move(msg)}; }
    };

}  // namespace microi_mpc
