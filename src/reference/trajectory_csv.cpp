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

        void writeRow(std::ostream &out, const MirFrame &frame)
        {
            writeNumber(out, frame.time_s);
            const JointPosition *blocks[] = {&frame.position_rad, &frame.velocity_rad_s, &frame.acceleration_rad_s2,
                                             &frame.jerk_rad_s3};
            for (const auto *block : blocks)
            {
                for (size_t j = 0; j < constants::kNumArmAxes; ++j)
                {
                    out << ',';
                    writeNumber(out, (*block)[j]);
                }
            }
            out << '\n';
        }
    }  // namespace

    Result<void> writeTrajectoryCsv(const std::string &path, const std::vector<MirFrame> &frames)
    {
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
        out << kTrajectoryCsvHeader << '\n';
        out << std::defaultfloat;
        for (const auto &frame : frames)
        {
            writeRow(out, frame);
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
        auto frames = mirPlanStates(waypoints_rad, limit, options);
        if (!frames)
        {
            return Result<void>::failure(frames.code, std::move(frames.message));
        }
        return writeTrajectoryCsv(path, frames.value);
    }

}  // namespace microi_mpc::reference
