#include "microi_mpc/error.h"

namespace microi_mpc
{

    const char *errorCodeToString(ErrorCode code) noexcept
    {
        switch (code)
        {
            case ErrorCode::kOk:
                return "kOk";
            case ErrorCode::kInvalidArgument:
                return "kInvalidArgument";
            case ErrorCode::kNotConnected:
                return "kNotConnected";
            case ErrorCode::kTimeout:
                return "kTimeout";
            case ErrorCode::kCommunicationError:
                return "kCommunicationError";
            case ErrorCode::kProtocolError:
                return "kProtocolError";
            case ErrorCode::kSessionNotReady:
                return "kSessionNotReady";
            case ErrorCode::kSolverFailed:
                return "kSolverFailed";
            case ErrorCode::kInfeasible:
                return "kInfeasible";
            case ErrorCode::kLimitViolation:
                return "kLimitViolation";
            case ErrorCode::kModelError:
                return "kModelError";
            case ErrorCode::kUnknownError:
                return "kUnknownError";
            default:
                return "kUnknownError";
        }
    }

}  // namespace microi_mpc
