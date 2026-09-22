#include "microi_mpc/reference/trajectory_csv.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>

namespace microi_mpc::reference
{

    namespace
    {
        void writeNumber(std::ostream &out, double value)
        {
            if (!std::isfinite(value))
            {
                out << 0;
                return;
            }
            if (value == 0.0)
            {
                out << 0;
                return;
            }
            out << std::setprecision(9) << value;
        }

        void writeRow(std::ostream &out, const MirFrame &frame, size_t dof)
        {
            writeNumber(out, frame.time_s);
            const JointPosition *blocks[] = {&frame.position, &frame.velocity, &frame.acceleration, &frame.jerk};
            for (const auto *block : blocks)
            {
                for (size_t j = 0; j < dof; ++j)
                {
                    out << ',';
                    writeNumber(out, (*block)[j]);
                }
            }
            out << '\n';
        }

        std::string headerForDof(size_t dof)
        {
            std::string header = "time_s";
            for (const char *quantity : {"pos", "vel", "acc", "jerk"})
            {
                for (size_t j = 0; j < dof; ++j)
                {
                    header += ",joint" + std::to_string(j + 1) + "_" + quantity;
                }
            }
            return header;
        }
    }  // namespace

    Result<void> writeTrajectoryCsv(const std::string &path, const std::vector<MirFrame> &frames, std::size_t dof)
    {
        if (dof == 0 || dof > constants::kMaxAxes)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "writeTrajectoryCsv: dof out of range");
        }
        using Out = Result<void>;
        if (path.empty())
        {
            return Out::failure(ErrorCode::kInvalidArgument, "writeTrajectoryCsv: empty path");
        }
        if (frames.empty())
        {
            return Out::failure(ErrorCode::kInvalidArgument, "writeTrajectoryCsv: no frames");
        }

        const auto parent = std::filesystem::path(path).parent_path();
        if (!parent.empty())
        {
            std::error_code ec;
            std::filesystem::create_directories(parent, ec);
            if (ec)
            {
                return Out::failure(ErrorCode::kUnknownError, "writeTrajectoryCsv: mkdir " + parent.string());
            }
        }

        std::ofstream out(path, std::ios::out | std::ios::trunc);
        if (!out)
        {
            return Out::failure(ErrorCode::kUnknownError, "writeTrajectoryCsv: cannot open " + path);
        }
        out << headerForDof(dof) << '\n';
        out << std::defaultfloat;
        for (const auto &frame : frames)
        {
            writeRow(out, frame, dof);
        }
        if (!out)
        {
            return Out::failure(ErrorCode::kUnknownError, "writeTrajectoryCsv: write failed " + path);
        }
        return Out::success();
    }

    Result<void> mirPlanCsv(const std::string &path, const std::vector<JointPosition> &waypoints_rad,
                            const robot_model::JointLimit &limit, const MirPlanOptions &options)
    {
        if (limit.dof == 0)
        {
            return Result<void>::failure(ErrorCode::kInvalidArgument, "mirPlanCsv needs a JointLimit with dof set");
        }
        auto frames = mirPlanStates(waypoints_rad, limit, options);
        if (!frames)
        {
            return Result<void>::failure(frames.code, std::move(frames.message));
        }
        return writeTrajectoryCsv(path, frames.value, limit.dof);
    }

}  // namespace microi_mpc::reference
