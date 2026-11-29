#include "caller_affinity.h"
#include "cpu_residency.h"
#include "damping_feedback_cost.h"
#include "experimental_bspline_provider.h"
#include "merit_globalization.h"
#include "query_realtime.h"
#include "stream_observer.h"
#include "target_sequence_config.h"

#include <microi_mpc/mpc/hpipm_solver.h>
#include <microi_mpc/reference/mir_p2p.h>
#include <microi_mpc/safety/analytic_limits.h>
#include <microi_mpc/transport/recording_transport.h>
#include <mora/common/logger_helper.h>
#include <ruckig/ruckig.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iostream>
#include <optional>
#include <random>
#include <string_view>

namespace microi_mpc::experiment { void setQp20CorrectionPolicy(bool, bool) noexcept; }
#ifdef MICROI_MPC_C12B_DEADLINE_OPTIMIZATION
namespace microi_mpc::experiment { void setDeadlineTrialTrust(double) noexcept; }
#endif

namespace
{
    using namespace microi_mpc;
    using Json = nlohmann::json;
    using Clock = std::chrono::steady_clock;
    constexpr double kPeriod = .016;
    constexpr int kPacketSamples = 16;
    constexpr double kSamplePeriod = .001;
    constexpr double kGeometryTolerance = 1e-5;
    constexpr double kDampingBoundaryM = .001;
    constexpr double kStallGoalDistanceRad = .01;
    constexpr int kDampingRampCycles = 16;
    constexpr int kMaximumTimedCases = 50;
    std::atomic<bool> cancelled{false};

    void require(bool ok, const char* message)
    {
        if (!ok) throw std::runtime_error(message);
    }

    template<class T> T checked(Result<T> result)
    {
        if (!result) throw std::runtime_error(result.message);
        return std::move(result.value);
    }

    void checked(Result<void> result)
    {
        if (!result) throw std::runtime_error(result.message);
    }

    JointPosition joint(const Json& value)
    {
        require(value.is_array() && value.size() == 6, "expected six joint values");
        JointPosition out{};
        for (int j = 0; j < 6; ++j)
        {
            out[j] = value.at(j).get<double>();
            require(std::isfinite(out[j]), "nonfinite joint");
        }
        return out;
    }

    Json six(const JointPosition& q) { return std::vector<double>(q.begin(), q.begin() + 6); }
    Json xyz(const Eigen::Vector3d& p) { return {p.x(), p.y(), p.z()}; }
    Json finite(double v) { return std::isfinite(v) ? Json(v) : Json(nullptr); }

    collision::SceneLoaderOptions bareFlange()
    {
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        return options;
    }

    struct Clearance
    {
        double environment = INFINITY;
        double self = INFINITY;
        std::string pair;

        bool safe(double tolerance = 0) const
        {
            return environment >= -tolerance && self >= -tolerance;
        }

        Json report(double environment_gap) const
        {
            return {{"environment_distance_m", finite(environment + environment_gap)},
                    {"self_distance_m", finite(self + constants::kSelfCollisionSafeDistanceM)},
                    {"environment_pair", pair}};
        }
    };

    class OriginalGeometry
    {
        std::vector<collision::ContactRow> rows_;
    public:
        collision::CollisionQuery query;

        OriginalGeometry(const Json& request, const MicroiMPCConfig& config)
        {
            checked(query.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"), 0, bareFlange())),
                                     config.collision));
        }

        void lowerBoundsAt(const JointPosition& q, Clearance& minimum)
        {
            checked(query.query(q, rows_, false));
            require(!query.coverageTruncated(), "original geometry query truncated");
            for (const auto& row : rows_)
            {
                require(std::isfinite(row.h), "nonfinite original geometry row");
                if (row.is_self_collision) minimum.self = std::min(minimum.self, row.h);
                else if (row.h < minimum.environment)
                {
                    minimum.environment = row.h;
                    minimum.pair = row.pair_key;
                }
            }
        }
    };

    bool insideLimits(const robot_model::JointLimit& limits, const JointPosition& q)
    {
        for (int j = 0; j < 6; ++j)
            if (!std::isfinite(q[j]) || q[j] < limits.position_min[j] || q[j] > limits.position_max[j])
                return false;
        return true;
    }

    robot_model::JointLimit scaledLimits(robot_model::JointLimit limits)
    {
        require(limits.dof == 6, "expected C12B with six axes");
        for (int j = 0; j < 6; ++j) limits.velocity_max[j] *= .5;
        return limits;
    }

    const char* screenDirectSegment(OriginalGeometry& original, const robot_model::JointLimit& limits,
                                    const reference::MirPlanOptions& mir, double gap,
                                    const JointPosition& start, const JointPosition& goal, Json& record,
                                    experiment::BsplineProvider* field = nullptr)
    {
        const auto baseline = reference::mirPlanStates({start, goal}, limits, mir);
        if (!baseline || baseline.value.size() < 3) return "mir_failure";
        if (jointMaxAbsDiff(baseline.value.back().position, goal) > 1e-4) return "incomplete_mir";
        Clearance direct;
        Json first_violation;
        for (std::size_t k = 1; k + 1 < baseline.value.size(); ++k)
        {
            require(!cancelled, "sampling cancelled");
            Clearance here;
            original.lowerBoundsAt(baseline.value[k].position, here);
            if (here.environment < -kGeometryTolerance && first_violation.is_null())
                first_violation = {{"time_s", baseline.value[k].time_s}, {"pair", here.pair}};
            if (here.environment < direct.environment)
            {
                direct.environment = here.environment;
                direct.pair = here.pair;
            }
            direct.self = std::min(direct.self, here.self);
        }
        record["direct_mir"] = {{"duration_s", baseline.value.back().time_s},
            {"clearance", direct.report(gap)}, {"first_environment_violation", first_violation}};
        if (first_violation.is_null()) return "direct_environment_clear";
        record["obstruction"] = direct.environment + gap < 0 ? "intersection" : "clearance_only";
        if (field)
        {
            std::vector<cbf::CbfRow> rows;
            for (const auto& point : baseline.value)
            {
                require(!cancelled, "sampling cancelled");
                const auto result = field->queryClearance(original.query, point.position, rows);
                if (!result)
                {
                    record["provider_error"] = result.message;
                    record["first_provider_failure_s"] = point.time_s;
                    return "direct_provider_unavailable";
                }
            }
            record["direct_provider_samples"] = baseline.value.size();
        }
        return "selected";
    }

    Json screenReplacementSegments(const Json& request, const MicroiMPCConfig& config, const Json& segments)
    {
        OriginalGeometry original(request, config);
        auto serial = request;
        serial["query_workers"] = 1;
        serial["query_caller_participates"] = false;
        serial["query_realtime_priority"] = 0;
        serial.erase("query_affinity_cpus");
        experiment::BsplineProvider field(serial);
        robot_model::RobotModelAdapter model;
        checked(model.loadFromUrdf(request.at("arm_urdf")));
        const auto limits = scaledLimits(model.jointLimit());
        reference::MirPlanOptions mir;
        mir.dt = kSamplePeriod;
        mir.speed_scale = config.mir.speed_scale;
        mir.hold_seconds = 0;
        const double gap = config.collision.safe_distance_m;
        Json results = Json::array();
        std::vector<cbf::CbfRow> rows;
        for (const auto& segment : segments)
        {
            const auto start = joint(segment.at("direct_start_rad"));
            const auto goal = joint(segment.at("goal_rad"));
            require(insideLimits(limits, start) && insideLimits(limits, goal), "joint limits on replacement segment");
            Json record = segment;
            const auto check_endpoint = [&](const JointPosition& position, const char* side)
            {
                Clearance endpoint;
                original.lowerBoundsAt(position, endpoint);
                const auto field_result = field.queryClearance(original.query, position, rows);
                auto& audit = record[side];
                audit = {{"original", endpoint.report(gap)},
                         {"provider_h_m", field_result ? finite(field_result.value) : Json(nullptr)}};
                if (!field_result) audit["provider_error"] = field_result.message;
                return endpoint.safe() && field_result && !std::isnan(field_result.value) && field_result.value >= 0;
            };
            if (check_endpoint(start, "start") && check_endpoint(goal, "goal"))
                record["screening"] = screenDirectSegment(original, limits, mir, gap, start, goal, record, &field);
            else
                record["screening"] = "unsafe_endpoint";
            results.push_back(std::move(record));
        }
        return results;
    }

    Json sample(const Json& request, const MicroiMPCConfig& config, std::uint32_t seed, int count,
                int maximum_draws, int chain_length, bool dangerous = false, const Json* previous_cases = nullptr)
    {
        require(chain_length >= 1 && chain_length <= 25, "chain length must be in [1, 25]");
        require(!dangerous || (count > 0 && count <= 200 && maximum_draws >= count && count % 5 == 0),
                "dangerous sampling requires a multiple of five targets up to 200");
        // Signed environment distances in metres, interleaved across five bands.
        constexpr std::array<double, 6> depth_edges{-.050, -.030, -.010, .005, .020, .029};
        constexpr std::array<std::size_t, 5> depth_order{4, 0, 2, 3, 1};
        OriginalGeometry original(request, config);
        auto serial = request;
        serial["query_workers"] = 1;
        serial["query_caller_participates"] = false;
        serial["query_realtime_priority"] = 0;
        serial.erase("query_affinity_cpus");
        experiment::BsplineProvider provider(serial);
        const auto robot = original.query.scene().robot;
        robot_model::RobotModelAdapter model;
        checked(model.loadFromUrdf(request.at("arm_urdf")));
        const auto limits = scaledLimits(model.jointLimit());
        const auto start = joint(request.at("start"));
        Clearance start_minimum;
        original.lowerBoundsAt(start, start_minimum);
        std::vector<cbf::CbfRow> rows;
        require(insideLimits(limits, start) && start_minimum.safe() &&
                checked(provider.queryClearance(original.query, start, rows)) >= 0, "benchmark start failed safety screening");

        struct Anchor
        {
            std::string name;
            mora::JointArray seed;
            mora::SE3 world_pose;
        };
        std::vector<Anchor> anchors;
        const auto world_from_robot = robot->GetUserFrame();
        const auto robot_from_world = world_from_robot.inverse();
        for (int i = 0; i < 17; ++i)
        {
            const auto& target = request.at("targets").at(i);
            const auto q = joint(target.at("position"));
            mora::JointArray ik_seed(6);
            for (int j = 0; j < 6; ++j) ik_seed[j] = q[j];
            anchors.push_back({target.at("name"), ik_seed, world_from_robot * robot->ComputeFK(ik_seed)});
        }
        std::mt19937 rng(seed);
        std::shuffle(anchors.begin(), anchors.end(), rng);
        // Bounds refer to the workspace boxes around the existing frame approaches.
        const Eigen::Vector3d halfwidth(.12, .12, .14);
        constexpr double rotation_half_range = .40;
        std::uniform_real_distribution<double> symmetric(-1., 1.);
        reference::MirPlanOptions mir;
        mir.dt = kSamplePeriod;
        mir.speed_scale = config.mir.speed_scale;
        mir.hold_seconds = 0;
        Json draws = Json::array(), selected = Json::array(), counts = Json::object();
        std::vector<JointPosition> chosen;
        std::vector<JointPosition> previous_positions;
        std::vector<mora::SE3> chosen_poses;
        if (previous_cases)
        {
            for (const auto& previous : previous_cases->at("cases"))
            {
                const auto q = joint(previous.at("goal_rad"));
                previous_positions.push_back(q);
                if (!previous.value("dangerous_goal", false)) continue;
                mora::JointArray joints(6);
                for (int j = 0; j < 6; ++j) joints[j] = q[j];
                chosen_poses.push_back(world_from_robot * robot->ComputeFK(joints));
            }
        }
        const double gap = config.collision.safe_distance_m;
        for (int i = 0; i < maximum_draws && static_cast<int>(chosen.size()) < count && !cancelled; ++i)
        {
            const auto& anchor = anchors[i % anchors.size()];
            auto pose = anchor.world_pose;
            for (int j = 0; j < 3; ++j) pose.translation()[j] += halfwidth[j] * symmetric(rng);
            Eigen::Vector3d rotation;
            for (int j = 0; j < 3; ++j) rotation[j] = rotation_half_range * symmetric(rng);
            pose.linear() *= (Eigen::AngleAxisd(rotation.x(), Eigen::Vector3d::UnitX()) *
                              Eigen::AngleAxisd(rotation.y(), Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(rotation.z(), Eigen::Vector3d::UnitZ())).toRotationMatrix();
            Json draw{{"id", i + 1}, {"region", anchor.name}, {"tcp_world_m", xyz(pose.translation())},
                      {"rotation_offset_xyz_rad", xyz(rotation)}};
            const auto segment = chosen.size() % chain_length;
            const auto& direct_start = segment == 0 ? start : chosen.back();
            if (chain_length > 1)
            {
                draw["chain_index"] = chosen.size() / chain_length + 1;
                draw["segment_index"] = segment + 1;
                draw["direct_start_rad"] = six(direct_start);
            }
            const auto classify = [&]() -> const char*
            {
                mora::JointArray ik;
                if (robot->ComputeIK(robot_from_world * pose, anchor.seed, &ik) != mora::IKStatus::kSuccess ||
                    ik.size() != 6 || !ik.allFinite()) return "ik_failure";
                const auto fk = world_from_robot * robot->ComputeFK(ik);
                if ((fk.translation()-pose.translation()).norm() > 1e-4 ||
                    Eigen::AngleAxisd(fk.linear() * pose.linear().transpose()).angle() > 1e-3) return "ik_pose_error";
                JointPosition goal{};
                for (int j = 0; j < 6; ++j) goal[j] = ik[j];
                draw["goal_rad"] = six(goal);
                if (!insideLimits(limits, goal)) return "joint_limits";
                for (const auto& q : chosen)
                    if (jointMaxAbsDiff(q, goal) < .01) return "duplicate_goal";
                for (const auto& q : previous_positions)
                    if (jointMaxAbsDiff(q, goal) < .01) return "duplicate_previous_goal";
                Clearance endpoint;
                original.lowerBoundsAt(goal, endpoint);
                draw["endpoint_original"] = endpoint.report(gap);
                if (dangerous)
                {
                    if (endpoint.self < 0) return "unsafe_original_self_collision";
                    const double distance = endpoint.environment + gap;
                    const auto band = depth_order[chosen.size() % depth_order.size()];
                    if (distance < depth_edges[band] || distance >= depth_edges[band + 1])
                        return "outside_requested_distance_band";
                    for (const auto& previous : chosen_poses)
                        if ((fk.translation() - previous.translation()).norm() < .10)
                            return "tcp_too_close";
                    if (!chosen_poses.empty() &&
                        Eigen::AngleAxisd(fk.linear() * chosen_poses.back().linear().transpose()).angle() < .5)
                        return "orientation_too_close";
                }
                else if (!endpoint.safe()) return "unsafe_original_endpoint";
                const auto online = provider.queryClearance(original.query, goal, rows);
                if (!online)
                {
                    draw["provider_error"] = online.message;
                    return "endpoint_provider_unavailable";
                }
                draw["endpoint_provider_h_m"] = finite(online.value);
                if (dangerous)
                {
                    if (!std::isfinite(online.value) || online.value >= -kGeometryTolerance)
                        return "provider_endpoint_not_unsafe";
                    draw["dangerous_goal"] = true;
                    draw["obstruction"] = "unsafe_endpoint";
                    draw["tcp_world_m"] = xyz(fk.translation());
                    if (!chosen_poses.empty())
                        draw["orientation_change_rad"] =
                            Eigen::AngleAxisd(fk.linear() * chosen_poses.back().linear().transpose()).angle();
                    chosen.push_back(goal);
                    chosen_poses.push_back(fk);
                    return "selected";
                }
                if (std::isnan(online.value) || online.value < 0) return "unsafe_provider_endpoint";
                const auto* outcome = screenDirectSegment(original, limits, mir, gap, direct_start, goal, draw);
                if (std::string_view(outcome) == "selected") chosen.push_back(goal);
                return outcome;
            };
            const std::string reason = classify();
            draw["screening"] = reason;
            counts[reason] = counts.value(reason, 0) + 1;
            if (reason == "selected") selected.push_back(draw);
            draws.push_back(std::move(draw));
        }
        return {{"seed", seed}, {"requested_cases", count}, {"maximum_draws", maximum_draws},
                {"chain_length", chain_length},
                {"start_rad", six(start)}, {"start_original", start_minimum.report(gap)},
                {"cartesian_box_halfwidth_m", xyz(halfwidth)}, {"rotation_half_range_rad", rotation_half_range},
                {"direct_sample_s", kSamplePeriod}, {"mir_speed_scale", mir.speed_scale},
                {"counts", counts}, {"draws", draws}, {"cases", selected}};
    }

    class PacedRecording final : public transport::RecordingTransport
    {
        Clock::time_point origin_{};
    public:
        Result<void> sendSegment(const std::vector<transport::RealtimeCommand>& points) override
        {
            if (points.front().seq == 0) origin_ = Clock::now();
            return RecordingTransport::sendSegment(points);
        }

        Result<void> waitAck(std::uint32_t seq) override
        {
            if (seq >= 3)
                std::this_thread::sleep_until(origin_ + std::chrono::milliseconds(16 * (seq - 2)));
            return RecordingTransport::waitAck(seq);
        }

        double diagnosticBudget(std::uint32_t seq, Clock::time_point now) const
        {
            const double elapsed = std::chrono::duration<double>(now - origin_).count();
            return c12b_test::AckedQueueGuard::availableWorkSeconds(
                seq * kPeriod - elapsed - c12b_test::AckedQueueGuard::kClockAllowanceS);
        }

        void pauseFor(double seconds)
        {
            origin_ += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
        }

        void pauseToPreviousAck(std::uint32_t seq, Clock::time_point now)
        {
            const auto previous = std::chrono::milliseconds(16 * (seq > 3 ? seq - 3 : 0));
            origin_ = now - previous;
        }
    };

    struct State { JointPosition q{}, v{}, a{}; };

    State commandState(const Json& value)
    {
        return {joint(value.at("q")), joint(value.at("v")), joint(value.at("a"))};
    }

    struct PrefillSegment
    {
        State start;
        JointPosition jerk;
    };

    struct BrakingReference
    {
        JointPosition target{};
        double duration_s = 0., minimum_h_m = INFINITY;
        std::size_t geometry_samples = 0;
    };

    void validateBrakingReference(const State& start, const robot_model::JointLimit& limits,
                                  const MicroiMPCConfig& config, experiment::BsplineProvider& provider,
                                  collision::CollisionQuery& query, BrakingReference& brake)
    {
        // Velocity-mode Ruckig selects the endpoint from the full moving state.
        // The position-mode MIR reference to that endpoint is checked separately.
        ruckig::InputParameter<6> input;
        input.control_interface = ruckig::ControlInterface::Velocity;
        input.synchronization = ruckig::Synchronization::None;
        for (std::size_t joint = 0; joint < 6; ++joint)
        {
            input.current_position[joint] = start.q[joint];
            input.current_velocity[joint] = start.v[joint];
            input.current_acceleration[joint] = start.a[joint];
            input.target_velocity[joint] = input.target_acceleration[joint] = 0.;
            input.max_velocity[joint] = limits.velocity_max[joint];
            input.max_acceleration[joint] = limits.acceleration_max[joint];
            input.max_jerk[joint] = limits.jerk_max[joint];
        }
        ruckig::Ruckig<6> solver;
        ruckig::Trajectory<6> stopping;
        require(solver.calculate(input, stopping) == ruckig::Result::Working,
                "could not calculate the velocity-mode braking endpoint");
        const auto horizon_samples = config.mpc.horizon * kPacketSamples;
        // Reserve one extra frame so the horizon boundary can be checked even
        // when MIR puts the exact terminal state between two sample times.
        const double maximum_duration = horizon_samples * kSamplePeriod;
        require(stopping.get_duration() <= maximum_duration, "braking exceeds the prediction horizon");
        std::array<double, 6> terminal{};
        stopping.at_time(stopping.get_duration(), terminal);
        std::copy(terminal.begin(), terminal.end(), brake.target.begin());
        require(insideLimits(limits, brake.target), "braking target outside joint position limits");

        reference::MirPlanOptions options;
        options.dt = kSamplePeriod;
        options.speed_scale = 1.;
        options.hold_seconds = 0.;
        options.max_frames = horizon_samples + 2;
        options.start_velocity = start.v;
        options.start_acceleration = start.a;
        const auto frames = checked(reference::mirPlanStates({start.q, brake.target}, limits, options));
        require(!frames.empty(), "MIR returned an empty braking reference");
        const auto& last = frames.back();
        brake.duration_s = last.time_s;
        require(last.time_s <= maximum_duration + 1e-9 && jointMaxAbsDiff(last.position, brake.target) <= 1e-8 &&
                    jointMaxAbsDiff(last.velocity, {}) <= 1e-8 && jointMaxAbsDiff(last.acceleration, {}) <= 1e-8,
                "MIR braking reference did not reach rest within the prediction horizon");

        const auto stride = kPacketSamples / config.cbf.prediction.segment_samples;
        std::vector<std::vector<cbf::CbfRow>> rows((frames.size() - 1) / stride + 2);
        std::vector<collision::PredictionGeometryRequest> requests;
        requests.reserve(rows.size());
        for (std::size_t i = 0; i < frames.size(); ++i)
        {
            const auto& frame = frames[i];
            require(safety::checkAnalyticState(limits, frame.position, frame.velocity, frame.acceleration,
                                               frame.jerk).valid, "MIR braking reference violated a motion limit");
            if (i % stride == 0 || i + 1 == frames.size())
                requests.push_back({frame.position, {}, &rows[requests.size()], true});
        }
        brake.geometry_samples = requests.size();
        const auto minima = checked(provider.queryBatch(query, requests));
        require(minima.size() == requests.size() &&
                    std::all_of(minima.begin(), minima.end(), [](double h) { return std::isfinite(h); }),
                "incomplete braking reference clearance check");
        brake.minimum_h_m = *std::min_element(minima.begin(), minima.end());
        require(brake.minimum_h_m >= -kGeometryTolerance, "braking reference clearance below threshold");
    }

    State stateAt(const State& start, const JointPosition& jerk, double t)
    {
        auto out = start;
        for (int j = 0; j < 6; ++j)
        {
            out.q[j] += start.v[j]*t + start.a[j]*t*t/2 + jerk[j]*t*t*t/6;
            out.v[j] += start.a[j]*t + jerk[j]*t*t/2;
            out.a[j] += jerk[j]*t;
        }
        return out;
    }

    void fillPacket(std::vector<transport::RealtimeCommand>& points, const State& start,
                    const JointPosition& jerk, std::uint32_t seq, bool hold, bool final)
    {
        for (int i = 0; i < kPacketSamples; ++i)
        {
            const auto state = stateAt(start, jerk, hold ? 0 : (i+1)*kSamplePeriod);
            auto& p = points[i];
            p.position = state.q;
            p.velocity = state.v;
            p.acceleration = state.a;
            p.seq = seq;
            p.time_from_start_s = (seq * kPacketSamples + i) * kSamplePeriod;
            p.last_fragment = final;
        }
    }

    struct PreparationProfile
    {
        bool candidate_rows = false;
        std::uint64_t qp_calls = 0;
        double geometry_ms = 0, assembly_ms = 0, ipm_ms = 0, projection_ms = 0;

        Json report() const
        {
            return {{"candidate_rows", candidate_rows}, {"geometry_batch_ms", geometry_ms}, {"qp_calls", qp_calls},
                    {"qp_assembly_ms", assembly_ms}, {"qp_ipm_ms", ipm_ms},
                    {"qp_projection_ms", projection_ms}};
        }
    };

    struct Cycle
    {
        State initial, end;
        JointPosition jerk;
        double work_ms, budget_ms, prediction_h, damping_weight;
        int geometry_iterations, solver_iterations;
        PreparationProfile preparation;
        double predicted_goal_error_rad = NAN;
        bool reused_feasible_seed = false;
    };

    struct Trial
    {
        std::vector<Cycle> cycles;
        State start;
        bool attempted = false;
        std::uint32_t first_sequence = 0;
        std::string failure, phase;
        double failed_ms = 0, failed_budget_ms = 0;
        std::optional<PreparationProfile> failed_preparation;
        int final_settle_count = 0;
        std::size_t independent_stop_cycle = 0;
        std::size_t stall_trigger_cycle = 0;
        std::size_t hold_switch_cycle = 0;
        std::optional<BrakingReference> braking_reference;
        Json deadline_retries = Json::array();
        std::size_t paused_queue_admissions = 0;
    };

    struct Playback
    {
        PacedRecording recording;
        c12b_test::StreamObserver observer;
        std::vector<transport::RealtimeCommand> points = std::vector<transport::RealtimeCommand>(kPacketSamples);
        std::uint32_t next_sequence = 2;
        int row_countdown = 0;

        Playback(const State& initial, std::size_t maximum_cycles, bool continue_on_timeout,
                 const std::vector<PrefillSegment>& prefix)
            : observer(recording, 0, 2, !continue_on_timeout)
        {
            const auto packets = maximum_cycles + next_sequence;
            recording.sent.reserve(packets * kPacketSamples);
            recording.acks.reserve(packets);
            recording.segment_sizes.reserve(packets);
            for (std::uint32_t seq = 0; seq < next_sequence; ++seq)
            {
                if (prefix.empty()) fillPacket(points, initial, {}, seq, true, false);
                else fillPacket(points, prefix.at(seq).start, prefix.at(seq).jerk, seq, false, false);
                checked(observer.sendSegment(points));
            }
            checked(observer.waitAck(0));
            checked(observer.waitAck(1));
        }
    };

    struct RunOptions
    {
        double damping_weight = 0., stop_drift_rad = .0002, stop_acceleration_rad_s2 = .0025;
        std::size_t endpoint_cycles = 64, first_knot_cycles = 125, stop_dwell_cycles = 100;
        bool early_stop = false;
        int qp_cap = 12;
        bool hold_on_stall = false;
        bool clear_environment_after_stall = false;
        int clear_after_stall_cycles = 20;
        bool resume_on_clear = false;
        bool stall_regulate = false;
        double resume_clearance_m = 0.002;
        int resume_cycles = 8;
        bool brake_on_stall = false;
        std::size_t hold_confirmation_cycles = 0;
        double hold_progress_rad = .01;
        bool continue_on_timeout = false;
        bool independent_stop = false;

        static RunOptions parse(std::string_view argument)
        {
            const auto spec = Json::parse(argument);
            RunOptions options{spec.at("damping_weight"), spec.at("stop_drift_rad"),
                               spec.at("stop_acceleration_rad_s2"),
                               spec.at("endpoint_cycles"), spec.at("first_knot_cycles"),
                               spec.at("stop_dwell_cycles"), spec.at("early_stop"), spec.value("qp_cap", 12),
                               spec.value("hold_on_stall", false),
                               spec.value("clear_environment_after_stall", false),
                               spec.value("clear_after_stall_cycles", 20),
                               spec.value("resume_on_clear", false),
                               spec.value("stall_regulate", false),
                               spec.value("resume_clearance_m", 0.002),
                               spec.value("resume_cycles", 8), spec.value("brake_on_stall", false),
                               spec.value("hold_confirmation_cycles", std::size_t{0}), spec.value("hold_progress_rad", .01),
                               spec.value("continue_on_timeout", false)};
            require(std::isfinite(options.damping_weight) && options.damping_weight >= 0. &&
                    std::isfinite(options.stop_drift_rad) && options.stop_drift_rad > 0. &&
                    std::isfinite(options.stop_acceleration_rad_s2) && options.stop_acceleration_rad_s2 > 0. &&
                    options.endpoint_cycles >= 2 && options.endpoint_cycles <= options.first_knot_cycles &&
                    options.first_knot_cycles <= 1250 && options.stop_dwell_cycles >= 1 &&
                    options.stop_dwell_cycles <= 1250 && options.qp_cap > 0 &&
                    options.clear_after_stall_cycles >= 1 && options.resume_clearance_m > 0. &&
                    options.resume_cycles >= 1, "invalid offline run options");
            require(!options.brake_on_stall || (!options.hold_on_stall && !options.stall_regulate &&
                                               !options.clear_environment_after_stall && options.early_stop),
                    "braking mode requires early stop and its own stationary-scene run");
            require(options.hold_confirmation_cycles <= 1250 && std::isfinite(options.hold_progress_rad) &&
                        options.hold_progress_rad > 0. && (options.hold_confirmation_cycles == 0 ||
                            (options.hold_on_stall && options.damping_weight > 0. && !options.stall_regulate)),
                    "invalid hold confirmation configuration");
            const bool can_confirm_stop = options.early_stop && options.hold_confirmation_cycles > 0;
            options.independent_stop = spec.value("independent_stop", can_confirm_stop);
            require(!options.independent_stop || can_confirm_stop,
                    "independent stop requires early stop and hold confirmation");
            return options;
        }
    };

    class SafeGoalDamping
    {
    public:
        SafeGoalDamping(const RunOptions& options, std::size_t horizon)
            : endpoint_errors_(options.endpoint_cycles), first_knots_(options.first_knot_cycles),
              horizon_(horizon), maximum_weight_(options.damping_weight) {}

        double weight() const { return maximum_weight_ * ramp_ / kDampingRampCycles; }
        bool active() const { return active_; }

        void advanceHold()
        {
            active_ = true;
            ramp_ = std::min(ramp_ + 1, kDampingRampCycles);
        }

        void observe(const mpc::MpcOutput& forecast, const JointPosition& goal)
        {
            require(forecast.predicted_knots.size() == horizon_ && std::isfinite(forecast.min_geometry_h),
                    "safe-goal damping requires an accepted forecast");
            const double error = jointMaxAbsDiff(forecast.predicted_knots.back(), goal);
            endpoint_errors_[next_ % endpoint_errors_.size()] = error;
            first_knots_[next_ % first_knots_.size()] = forecast.predicted_knots.front();
            ++next_;
            const bool near_boundary = forecast.min_geometry_h <= kDampingBoundaryM;
            boundary_cycles_ = near_boundary ? std::min(boundary_cycles_ + 1, first_knots_.size()) : 0;
            if (active_)
            {
                // Recovering new progress should give the original tracking objective back its full weight.
                release_cycles_ = error < activation_error_ - kStallGoalDistanceRad ? release_cycles_ + 1 : 0;
                if (release_cycles_ >= 8)
                {
                    active_ = false;
                    boundary_cycles_ = 0;
                }
            }
            else if (boundary_cycles_ >= endpoint_errors_.size() && error > kStallGoalDistanceRad)
            {
                const auto span = std::minmax_element(endpoint_errors_.begin(), endpoint_errors_.end());
                if ((*span.second - *span.first <= .01 && forecastErrorSpan(forecast, goal) <= .015)
                    || (boundary_cycles_ == first_knots_.size() && firstKnotSpan() <= .008))
                {
                    active_ = true;
                    activation_error_ = *span.first;
                    release_cycles_ = 0;
                }
            }
            ramp_ = active_ ? std::min(ramp_ + 1, kDampingRampCycles) : std::max(ramp_ - 1, 0);
        }

        void reset()
        {
            std::fill(endpoint_errors_.begin(), endpoint_errors_.end(), 0.);
            std::fill(first_knots_.begin(), first_knots_.end(), JointPosition{});
            next_ = boundary_cycles_ = 0;
            activation_error_ = 0.;
            ramp_ = release_cycles_ = 0;
            active_ = false;
        }

    private:
        static double forecastErrorSpan(const mpc::MpcOutput& forecast, const JointPosition& goal)
        {
            double minimum = INFINITY, maximum = 0.;
            for (const auto& knot : forecast.predicted_knots)
            {
                const double error = jointMaxAbsDiff(knot, goal);
                minimum = std::min(minimum, error);
                maximum = std::max(maximum, error);
            }
            return maximum - minimum;
        }

        double firstKnotSpan() const
        {
            JointPosition minimum = first_knots_.front(), maximum = minimum;
            for (const auto& knot : first_knots_)
                for (std::size_t j = 0; j < 6; ++j)
                {
                    minimum[j] = std::min(minimum[j], knot[j]);
                    maximum[j] = std::max(maximum[j], knot[j]);
                }
            return jointMaxAbsDiff(minimum, maximum);
        }

        std::vector<double> endpoint_errors_;
        std::vector<JointPosition> first_knots_;
        std::size_t horizon_;
        double maximum_weight_;
        std::size_t next_ = 0, boundary_cycles_ = 0;
        double activation_error_ = 0.;
        int ramp_ = 0, release_cycles_ = 0;
        bool active_ = false;
    };

    double jointGoalError(const JointPosition& position, const JointPosition& goal, std::size_t dof)
    {
        double squared = 0.;
        for (std::size_t joint = 0; joint < dof; ++joint)
        {
            const double error = position[joint] - goal[joint];
            squared += error * error;
        }
        return std::sqrt(squared);
    }

    class HoldConfirmation
    {
    public:
        explicit HoldConfirmation(const RunOptions& options)
            : cycles_(options.hold_confirmation_cycles), progress_rad_(options.hold_progress_rad) {}

        bool observe(bool suspected, bool near_boundary, double command_error, double predicted_error)
        {
            if (!near_boundary)
            {
                reset();
                return false;
            }
            if (!armed_)
            {
                if (suspected)
                {
                    armed_ = true;
                    command_best_ = command_error;
                    predicted_best_ = predicted_error;
                }
                return false;
            }
            // Each channel must improve on its own previous best by a useful
            // amount before it can extend observation.
            const bool command_progress = recordProgress(command_error, command_best_);
            const bool prediction_progress = recordProgress(predicted_error, predicted_best_);
            quiet_cycles_ = command_progress || prediction_progress ? 0 : quiet_cycles_ + 1;
            return quiet_cycles_ >= cycles_;
        }

        void reset()
        {
            armed_ = false;
            quiet_cycles_ = 0;
        }

    private:
        bool recordProgress(double error, double& best) const
        {
            if (best - error < progress_rad_) return false;
            best = error;
            return true;
        }

        std::size_t cycles_, quiet_cycles_ = 0;
        double progress_rad_, command_best_ = 0., predicted_best_ = 0.;
        bool armed_ = false;
    };

    class StopWindow
    {
        struct Span { JointPosition lower, upper; };
        std::vector<Span> spans_;
        std::size_t next_ = 0, count_ = 0;
        double drift_, velocity_, acceleration_;

    public:
        StopWindow(const RunOptions& options, double velocity)
            : spans_(options.stop_dwell_cycles), drift_(options.stop_drift_rad), velocity_(velocity),
              acceleration_(options.stop_acceleration_rad_s2) {}

        void reset() { next_ = count_ = 0; }

        bool observe(bool eligible, const State& start, const std::vector<transport::RealtimeCommand>& points)
        {
            if (!eligible || jointMaxAbsDiff(start.v, {}) > velocity_ || jointMaxAbsDiff(start.a, {}) > acceleration_)
            {
                count_ = 0;
                return false;
            }
            Span span{start.q, start.q};
            for (const auto& point : points)
            {
                if (jointMaxAbsDiff(point.velocity, {}) > velocity_ ||
                    jointMaxAbsDiff(point.acceleration, {}) > acceleration_)
                {
                    count_ = 0;
                    return false;
                }
                for (std::size_t j = 0; j < 6; ++j)
                {
                    span.lower[j] = std::min(span.lower[j], point.position[j]);
                    span.upper[j] = std::max(span.upper[j], point.position[j]);
                }
            }
            spans_[next_++ % spans_.size()] = span;
            count_ = std::min(count_ + 1, spans_.size());
            if (count_ != spans_.size()) return false;
            for (const auto& item : spans_)
                for (std::size_t j = 0; j < 6; ++j)
                {
                    span.lower[j] = std::min(span.lower[j], item.lower[j]);
                    span.upper[j] = std::max(span.upper[j], item.upper[j]);
                }
            return jointMaxAbsDiff(span.lower, span.upper) <= drift_;
        }
    };

    class PredictedRestWindow
    {
        StopWindow motion_;
        std::vector<double> terminal_errors_;
        std::size_t next_ = 0;
        double drift_;

    public:
        PredictedRestWindow(const RunOptions& options, double velocity)
            : motion_(options, velocity), terminal_errors_(options.stop_dwell_cycles),
              drift_(options.stop_drift_rad) {}

        bool observe(bool near_boundary, double terminal_error, const State& start,
                     const std::vector<transport::RealtimeCommand>& points)
        {
            terminal_errors_[next_++ % terminal_errors_.size()] = terminal_error;
            if (!motion_.observe(near_boundary, start, points))
                return false;
            // A forecast can repeatedly predict the same unexecuted improvement.
            const auto span = std::minmax_element(terminal_errors_.begin(), terminal_errors_.end());
            return *span.second - *span.first <= drift_;
        }
    };

    // Mechanism-test wrapper: when disabled, environment rows are replaced by a
    // neutral large clearance while self-collision rows and their identities
    // stay intact. The original geometry audit still sees the real scene, so a
    // resumed trajectory is a control-mechanism test, not a safety pass.
    class ClearableProvider final : public collision::PredictionGeometryProvider
    {
    public:
        explicit ClearableProvider(std::shared_ptr<collision::PredictionGeometryProvider> inner)
            : inner_(std::move(inner)) {}

        void setEnvironmentEnabled(bool enabled) noexcept { enabled_ = enabled; }

        Result<double> query(collision::CollisionQuery& original, const JointPosition& anchor,
                             const JointPosition& maximum_deviation,
                             std::vector<cbf::CbfRow>& rows) override
        {
            auto result = inner_->query(original, anchor, maximum_deviation, rows);
            if (!enabled_)
            {
                if (!result) rows.clear();
                return Result<double>::success(neutralizeRows(rows));
            }
            return result;
        }

        Result<double> queryWorkingSet(collision::CollisionQuery& original, const JointPosition& anchor,
                                       const JointPosition& maximum_deviation,
                                       const std::vector<std::string>& required,
                                       std::vector<cbf::CbfRow>& rows) override
        {
            auto result = inner_->queryWorkingSet(original, anchor, maximum_deviation, required, rows);
            if (!enabled_)
            {
                if (!result) { rows.clear(); addRequired(rows, &required); }
                return Result<double>::success(neutralizeRows(rows));
            }
            return result;
        }

        Result<double> queryClearance(collision::CollisionQuery& original, const JointPosition& anchor,
                                      std::vector<cbf::CbfRow>& rows) override
        {
            auto result = inner_->queryClearance(original, anchor, rows);
            if (!enabled_)
            {
                if (!result) rows.clear();
                return Result<double>::success(neutralizeRows(rows));
            }
            return result;
        }

        Result<double> queryWithClearance(collision::CollisionQuery& original,
                                          const collision::PredictionGeometryRequest& request) override
        {
            auto result = inner_->queryWithClearance(original, request);
            if (!enabled_)
            {
                if (!request.rows) return Result<double>::failure(ErrorCode::kInvalidArgument, "null geometry rows");
                if (!result) { request.rows->clear(); addRequired(*request.rows, request.required_pairs); }
                return Result<double>::success(neutralizeRows(*request.rows));
            }
            return result;
        }

        Result<std::vector<double>> queryBatch(
            collision::CollisionQuery& original,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            auto result = inner_->queryBatch(original, requests);
            if (!enabled_)
            {
                std::vector<double> minima(requests.size(), kNeutralH);
                for (std::size_t i = 0; i < requests.size(); ++i)
                {
                    if (!requests[i].rows)
                        return Result<std::vector<double>>::failure(ErrorCode::kInvalidArgument,
                                                                    "null geometry rows");
                    if (!result)
                    {
                        requests[i].rows->clear();
                        addRequired(*requests[i].rows, requests[i].required_pairs);
                    }
                    minima[i] = neutralizeRows(*requests[i].rows);
                }
                return Result<std::vector<double>>::success(std::move(minima));
            }
            return result;
        }

        bool usesBatchQueries() const noexcept override { return inner_->usesBatchQueries(); }
        bool supportsClearanceQueries() const noexcept override { return inner_->supportsClearanceQueries(); }
        bool supportsScheduledClearance() const noexcept override { return inner_->supportsScheduledClearance(); }
        void originalGeometryFallback() noexcept override { inner_->originalGeometryFallback(); }
        void originalGeometryCacheHits(int hits) noexcept override { inner_->originalGeometryCacheHits(hits); }

    private:
        void addRequired(std::vector<cbf::CbfRow>& rows, const std::vector<std::string>* required) const
        {
            if (!required) return;
            for (const auto& key : *required)
            {
                cbf::CbfRow row;
                row.h = kNeutralH;
                row.pair_key = key;
                row.active = true;
                rows.push_back(std::move(row));
            }
        }

        double neutralizeRows(std::vector<cbf::CbfRow>& rows) const
        {
            double minimum = kNeutralH;
            for (auto& row : rows)
            {
                if (!row.is_self_collision) row.h = kNeutralH;
                minimum = std::min(minimum, row.h);
            }
            return minimum;
        }

        std::shared_ptr<collision::PredictionGeometryProvider> inner_;
        bool enabled_ = true;
        static constexpr double kNeutralH = 1.0;
    };

    Trial execute(MicroiMPC& controller, const MicroiMPCConfig& config, experiment::BsplineProvider& provider,
                  ClearableProvider& clearable, collision::CollisionQuery& audit_query,
                  MicroiMPC* sgr_controller, Playback& playback,
                  const JointPosition& goal, const Json& request, bool last_goal, const RunOptions& options,
                  bool dangerous = false)
    {
        Trial trial;
        trial.attempted = true;
        trial.first_sequence = playback.next_sequence;
        const auto& initial_estimator = controller.estimator();
        trial.start = {initial_estimator.commandPosition(), initial_estimator.commandVelocity(),
                       initial_estimator.commandAcceleration()};
        const int maximum = request.at("maximum_cycles_per_target");
        const int settle_count = request.at("settle_cycles");
        const double settle_q = request.at("settle_position_rad");
        const double settle_v = request.at("settle_velocity_rad_s");
        const double settle_a = request.at("settle_acceleration_rad_s2");
        const int candidate_row_hold = request.value("latency_rows_hold", 4);
        const double candidate_row_min_budget_ms = request.value("candidate_row_min_budget_ms", 0.);
        const bool eager_geometry_correction = request.value("latency_eager_correction", false);
        const auto& limits = controller.model().jointLimit();
        trial.cycles.reserve(maximum);
        checked(controller.updateTarget(goal));
        const bool detect_stall = options.damping_weight > 0. || options.brake_on_stall;
        bool hold_active = false;
        JointPosition hold_target{};
        int hold_cycles = 0;
        bool cleared = false;
        bool regulating = false;
        int stall_cycles = 0;
        int resume_count = 0;
        bool switch_cleared = false;
        SafeGoalDamping damping(options, config.mpc.horizon);
        const bool confirm_hold = options.hold_confirmation_cycles > 0;
        HoldConfirmation confirmation(options);
        StopWindow stop(options, settle_v);
        std::optional<PredictedRestWindow> predicted_rest;
        if (options.independent_stop)
            predicted_rest.emplace(options, settle_v);
        experiment::DampingFeedbackCostScope reset_cost({0, 20, 100});
        auto& observer = playback.observer;
        auto& points = playback.points;
        auto& row_countdown = playback.row_countdown;
        double budget = 0, wait_ms = 0;
        PreparationProfile preparation;
        const char* phase = "queue_admission";
        auto began = Clock::now();
        const auto elapsed_ms = [&] { return std::chrono::duration<double, std::milli>(Clock::now()-began).count(); };
        try
        {
            for (int cycle = 0; cycle < maximum && !cancelled; ++cycle)
            {
                began = Clock::now();
                wait_ms = budget = 0;
                preparation = {};
                phase = "queue_admission";
                if (options.continue_on_timeout)
                {
                    budget = playback.recording.diagnosticBudget(playback.next_sequence, began);
                    if (budget <= 0.)
                    {
                        playback.recording.pauseToPreviousAck(playback.next_sequence, began);
                        ++trial.paused_queue_admissions;
                        budget = playback.recording.diagnosticBudget(playback.next_sequence, began);
                    }
                }
                else budget = checked(observer.admitWorkBudget());
                MicroiMPC& active = (regulating && sgr_controller) ? *sgr_controller : controller;
                const auto& estimator = active.estimator();
                const State start{estimator.commandPosition(), estimator.commandVelocity(), estimator.commandAcceleration()};
                if (options.brake_on_stall && trial.stall_trigger_cycle && !trial.braking_reference)
                {
                    phase = "braking_reference";
                    auto& brake = trial.braking_reference.emplace();
                    validateBrakingReference(start, limits, config, provider, audit_query, brake);
                    checked(active.updateTarget(brake.target));
                    if (!options.continue_on_timeout)
                        require(elapsed_ms() < 1000*budget, "braking reference exceeded the work deadline");
                }
                preparation.candidate_rows = row_countdown > 0 && 1000 * budget >= candidate_row_min_budget_ms;
                provider.setCandidateLinearization(preparation.candidate_rows);
                experiment::resetGlobalization(experiment::MeritPolicy::kCombined);
                experiment::setQp20CorrectionPolicy(eager_geometry_correction, true);
                const double damping_weight = damping.weight();
                if (detect_stall) experiment::exchangeDampingFeedbackCost({damping_weight, 20, 100});
                phase = "mpc";
                const auto geometry_before = provider.timing();
                const auto qp_before = mpc::hpipmDiagnostics();
                const double available = std::max(1e-6, budget - .001 * elapsed_ms());
                auto prepared = active.prepareStepWithBudget(available);
                if (options.continue_on_timeout && !prepared && !cancelled &&
                    (prepared.code == ErrorCode::kTimeout ||
                     (prepared.code == ErrorCode::kSolverFailed && prepared.message.find("deadline") != std::string::npos)))
                {
                    trial.deadline_retries.push_back({{"cycle", cycle + 1}, {"work_ms", elapsed_ms()},
                        {"budget_ms", 1000 * budget}, {"error", prepared.message}});
                    // Only a freshly prepared, fully validated command may advance the simulated packet sequence.
                    experiment::resetGlobalization(experiment::MeritPolicy::kCombined);
                    prepared = active.prepareStep();
                }
                const auto geometry_after = provider.timing();
                const auto qp_after = mpc::hpipmDiagnostics();
                preparation.geometry_ms = 1000 * (geometry_after.batch_wall - geometry_before.batch_wall);
                preparation.qp_calls = qp_after.calls - qp_before.calls;
                preparation.assembly_ms = qp_after.assembly_ms - qp_before.assembly_ms;
                preparation.ipm_ms = qp_after.ipm_ms - qp_before.ipm_ms;
                preparation.projection_ms = qp_after.geometry_projection_ms - qp_before.geometry_projection_ms;
                const auto step = checked(std::move(prepared));
                phase = "command_validation";
                const auto limits_check = safety::checkCubicSegment(limits, start.q, start.v, start.a, step.jerk,
                                                                   kPeriod);
                if (!limits_check.valid) throw std::runtime_error(limits_check.message());
                require(std::isfinite(step.min_geometry_h) && step.min_geometry_h >= -kGeometryTolerance,
                        "4N prediction geometry failed");
                const auto end = stateAt(start, step.jerk, kPeriod);
                const double goal_error = jointMaxAbsDiff(end.q, goal);
                const bool rest = !dangerous && goal_error <= settle_q && jointMaxAbsDiff(end.v, {}) <= settle_v &&
                                  jointMaxAbsDiff(end.a, {}) <= settle_a;
                trial.final_settle_count = rest ? trial.final_settle_count + 1 : 0;
                const bool settled = trial.final_settle_count >= settle_count;
                const auto seq = playback.next_sequence;
                fillPacket(points, start, step.jerk, seq, false, false);
                for (const auto& p : points)
                    require(safety::checkAnalyticState(limits, p.position, p.velocity, p.acceleration, step.jerk).valid,
                            "1 ms motion check failed");
                const bool hold_stop = (options.hold_on_stall && hold_active) || trial.braking_reference.has_value();
                const bool stop_eligible = confirm_hold ? hold_active :
                    damping.active() && (hold_stop || step.min_geometry_h <= kDampingBoundaryM);
                const bool partial = options.early_stop &&
                    stop.observe(stop_eligible && (dangerous || goal_error > settle_q), start, points);
                const bool final = (settled && last_goal) || (partial && (last_goal || !dangerous));
                if (final) for (auto& point : points) point.last_fragment = true;
                phase = "deadline_before_send";
                const double excess_before_send_s = std::max(0., .001 * elapsed_ms() - budget);
                if (options.continue_on_timeout) playback.recording.pauseFor(excess_before_send_s);
                else require(excess_before_send_s == 0., "work deadline before send");
                phase = "queue_send";
                checked(observer.sendSegment(points));
                if (!final)
                {
                    phase = "simulated_ack";
                    const auto started = Clock::now();
                    checked(observer.waitAck(seq));
                    wait_ms = std::chrono::duration<double, std::milli>(Clock::now()-started).count();
                }
                phase = "commit";
                checked(active.commitStep(step));
                ++playback.next_sequence;
                row_countdown = step.geometry_iterations > 1 || step.nonlinear_restorations > 0
                    ? candidate_row_hold : std::max(0, row_countdown-1);
                const State committed{estimator.commandPosition(), estimator.commandVelocity(), estimator.commandAcceleration()};
                trial.cycles.push_back({start, committed, step.jerk, elapsed_ms()-wait_ms, 1000*budget,
                                        step.min_geometry_h, damping_weight, step.geometry_iterations,
                                        step.solver_iterations, preparation, NAN, step.reused_feasible_seed});
                if (detect_stall && !settled && !partial)
                {
                    const auto* forecast = active.lastPredictionForAudit();
                    require(forecast, "missing accepted forecast for damping");
                    if (confirm_hold && hold_active) damping.advanceHold();
                    else damping.observe(*forecast, goal);
                    const bool far_from_goal = jointMaxAbsDiff(committed.q, goal) > kStallGoalDistanceRad;
                    const bool suspected = damping.active() && far_from_goal;
                    if (!trial.stall_trigger_cycle && suspected)
                        trial.stall_trigger_cycle = trial.cycles.size();
                    if (!options.stall_regulate && options.hold_on_stall && !hold_active)
                    {
                        bool switch_to_hold = suspected;
                        if (confirm_hold)
                        {
                            const double predicted_error = jointGoalError(forecast->predicted_knots.back(), goal,
                                                                          limits.dof);
                            trial.cycles.back().predicted_goal_error_rad = predicted_error;
                            switch_to_hold = confirmation.observe(suspected,
                                far_from_goal && forecast->min_geometry_h <= kDampingBoundaryM,
                                jointGoalError(committed.q, goal, limits.dof), predicted_error);
                        }
                        if (predicted_rest && !switch_to_hold &&
                            predicted_rest->observe(far_from_goal && forecast->min_geometry_h <= kDampingBoundaryM,
                                jointMaxAbsDiff(forecast->predicted_knots.back(), goal), start, points))
                        {
                            // The final stop window starts with the commands committed under hold.
                            trial.independent_stop_cycle = trial.cycles.size();
                            switch_to_hold = true;
                        }
                        if (switch_to_hold)
                        {
                            hold_target = committed.q;
                            checked(active.updateTarget(hold_target));
                            hold_active = true;
                            if (!trial.hold_switch_cycle) trial.hold_switch_cycle = trial.cycles.size();
                            if (confirm_hold && !damping.active()) damping.advanceHold();
                        }
                    }
                    // Same-goal PSF-to-SGR switch. The SGR controller keeps the
                    // original goal and projects it into the rest-reachable set;
                    // the normal segments never reach this branch.
                    if (options.stall_regulate && sgr_controller && !regulating && suspected)
                    {
                        const auto q = estimator.commandPosition();
                        const auto v = estimator.commandVelocity();
                        const auto a = estimator.commandAcceleration();
                        sgr_controller->reset(q);
                        const_cast<estimation::StateEstimator&>(sgr_controller->estimator())
                            .setCommandState(q, v, a);
                        checked(sgr_controller->setGoal(goal));
                        checked(sgr_controller->resetPredictionWarmStart());
                        regulating = true;
                        stall_cycles = resume_count = 0;
                        switch_cleared = false;
                    }
                    trial.cycles.back().work_ms = elapsed_ms()-wait_ms;
                }
                if (options.clear_environment_after_stall && hold_active && !cleared &&
                    ++hold_cycles >= options.clear_after_stall_cycles)
                {
                    clearable.setEnvironmentEnabled(false);
                    cleared = true;
                    if (options.resume_on_clear)
                    {
                        checked(controller.updateTarget(goal));
                        hold_active = false;
                        damping.reset();
                        confirmation.reset();
                        stop.reset();
                        trial.final_settle_count = 0;
                    }
                }
                if (options.clear_environment_after_stall && regulating && !switch_cleared &&
                    ++stall_cycles >= options.clear_after_stall_cycles)
                {
                    clearable.setEnvironmentEnabled(false);
                    switch_cleared = true;
                }
                if (options.stall_regulate && options.resume_on_clear && regulating && switch_cleared)
                {
                    const auto* sgr_forecast = sgr_controller->lastPredictionForAudit();
                    const bool clear = sgr_forecast && sgr_forecast->min_geometry_h > options.resume_clearance_m;
                    resume_count = clear ? resume_count + 1 : 0;
                    if (resume_count >= options.resume_cycles)
                    {
                        const auto q = sgr_controller->estimator().commandPosition();
                        const auto v = sgr_controller->estimator().commandVelocity();
                        const auto a = sgr_controller->estimator().commandAcceleration();
                        controller.reset(q);
                        const_cast<estimation::StateEstimator&>(controller.estimator())
                            .setCommandState(q, v, a);
                        checked(controller.updateTarget(goal));
                        checked(controller.resetPredictionWarmStart());
                        regulating = false;
                        damping.reset();
                        stop.reset();
                        trial.final_settle_count = 0;
                    }
                }
                phase = "deadline_after_commit";
                if (options.continue_on_timeout)
                    playback.recording.pauseFor(std::max(0., .001 * trial.cycles.back().work_ms - budget - excess_before_send_s));
                else require(trial.cycles.back().work_ms <= 32, "absolute work cap exceeded");
                if (settled) return trial;
                if (partial)
                {
                    trial.phase = dangerous ? "dangerous_goal_safe_stop" : "settled_short_of_goal";
                    if (!dangerous)
                        trial.failure = "clearance-boundary stop before reaching the goal";
                    return trial;
                }
            }
            trial.failure = cancelled ? "cancelled" : "target observation cap exhausted";
            trial.phase = "target_completion";
        }
        catch (const std::exception& error)
        {
            trial.failed_ms = elapsed_ms()-wait_ms;
            trial.failed_budget_ms = 1000*budget;
            trial.failed_preparation = preparation;
            trial.failure = error.what();
            trial.phase = phase;
        }
        return trial;
    }

    Json audit(const Trial& trial, const robot_model::JointLimit& limits, OriginalGeometry& original, double gap)
    {
        Clearance minimum;
        Json violation;
        std::size_t samples = 0;
        for (const auto& cycle : trial.cycles)
        {
            const auto& q = cycle.initial;
            require(safety::checkCubicSegment(limits, q.q, q.v, q.a, cycle.jerk, kPeriod).valid,
                    "motion extrema audit failed");
            for (int i = 1; i <= kPacketSamples; ++i)
            {
                ++samples;
                const auto state = stateAt(q, cycle.jerk, i*kSamplePeriod);
                Clearance here;
                original.lowerBoundsAt(state.q, here);
                if (here.environment < minimum.environment)
                {
                    minimum.environment = here.environment;
                    minimum.pair = here.pair;
                }
                minimum.self = std::min(minimum.self, here.self);
                if (!here.safe(kGeometryTolerance) && violation.is_null())
                    violation = {{"sample", samples}, {"clearance", here.report(gap)}};
            }
        }
        return {{"passed", samples > 0 && violation.is_null()}, {"samples", samples},
                {"first_violation", violation}, {"minimum", minimum.report(gap)}};
    }

    Json run(const Json& request, MicroiMPCConfig config, const Json& dataset, const RunOptions& options)
    {
        const int candidate_row_hold = request.value("latency_rows_hold", 4);
        const double candidate_row_min_budget_ms = request.value("candidate_row_min_budget_ms", 0.);
        require(candidate_row_hold >= 0 && std::isfinite(candidate_row_min_budget_ms) &&
                candidate_row_min_budget_ms >= 0 && candidate_row_min_budget_ms <= 32.,
                "invalid candidate row policy");
        const auto& cases = dataset.at("cases");
        require(!cases.empty() && cases.size() <= kMaximumTimedCases, "run at most 50 cases per timed batch");
        State initial{joint(dataset.at("start_rad"))};
        const auto chain_length = dataset.value("chain_length", 1);
        require(chain_length >= 1 && chain_length <= kMaximumTimedCases, "timed chain length must be in [1, 50]");
        std::vector<PrefillSegment> prefix;
        if (dataset.contains("committed_prefill"))
        {
            require(cases.size() == static_cast<std::size_t>(chain_length),
                    "committed prefill requires a single replay chain");
            const auto& prefill = dataset.at("committed_prefill");
            require(prefill.at("segments").is_array() && prefill.at("segments").size() == 2,
                    "committed prefill requires two segments");
            const auto endpoint = commandState(prefill.at("endpoint"));
            require(endpoint.q == initial.q, "committed prefill endpoint differs from dataset start");
            initial = endpoint;
            for (const auto& segment : prefill.at("segments"))
                prefix.push_back({commandState(segment.at("start")), joint(segment.at("jerk"))});
        }
        const auto maximum_cycles = request.at("maximum_cycles_per_target").get<std::size_t>();
        constexpr auto maximum_packets = c12b_test::AckedQueueGuard::kMaximumSamples / kPacketSamples;
        require(maximum_cycles > 0 && maximum_cycles <= (maximum_packets - 2) /
                std::min(static_cast<std::size_t>(chain_length), cases.size()),
                "timed chain exceeds the recording packet capacity");
        if (chain_length > 1)
        {
            const auto first_chain = cases.front().at("chain_index").get<std::size_t>();
            for (std::size_t i = 0; i < cases.size(); ++i)
            {
                const auto& item = cases[i];
                const auto segment = i % chain_length;
                const auto expected = segment == 0 ? initial.q : joint(cases[i-1].at("goal_rad"));
                require(item.at("chain_index") == first_chain + i / chain_length &&
                        item.at("segment_index") == segment + 1 &&
                        (item.value("dangerous_goal", false) || joint(item.at("direct_start_rad")) == expected),
                        "dataset is not an ordered chain of screened adjacent goals");
            }
        }
        auto provider = std::make_shared<experiment::BsplineProvider>(request);
        auto clearable = std::make_shared<ClearableProvider>(provider);
        MicroiMPC controller;
        checked(controller.loadRobotModel(request.at("arm_urdf")));
        const auto limits = scaledLimits(controller.model().jointLimit());
        for (std::size_t i = 0; i < prefix.size(); ++i)
        {
            const auto& segment = prefix[i];
            const auto& next = i + 1 < prefix.size() ? prefix[i + 1].start : initial;
            const auto end = stateAt(segment.start, segment.jerk, kPeriod);
            constexpr double replay_roundoff = safety::kLimitAbsoluteTolerance;
            require(jointMaxAbsDiff(end.q, next.q) <= replay_roundoff &&
                        jointMaxAbsDiff(end.v, next.v) <= replay_roundoff &&
                        jointMaxAbsDiff(end.a, next.a) <= replay_roundoff,
                    "committed prefill is discontinuous");
            require(safety::checkCubicSegment(limits, segment.start.q, segment.start.v, segment.start.a,
                                             segment.jerk, kPeriod).valid,
                    "committed prefill exceeds motion limits");
        }
        controller.model().setJointLimit(limits);
        config.mpc.max_solver_iterations = options.qp_cap;
        config.mpc.hpipm_primal_check_after = request.value("latency_primal_checkpoint", 8);
        require(config.mpc.hpipm_primal_check_after > 0 && config.mpc.hpipm_primal_check_after < options.qp_cap,
                "primal checkpoint must precede the final QP iteration");
        config.mpc.hpipm_primal_check_interval = 4;
        const bool adaptive_damping = options.damping_weight > 0.;
        const auto configure = [&](const MicroiMPCConfig& settings) {
            // Seed the HPIPM curvature bank with the full weight, then start each segment at zero.
            experiment::DampingFeedbackCostScope prepare_cost({options.damping_weight, 20, 100});
            checked(controller.configure(settings));
            controller.capturePredictionForAudit(adaptive_damping || options.brake_on_stall);
        };
        experiment::DampingFeedbackCostScope zero_damping({0, 20, 100});
        configure(config);
        checked(controller.loadScene(request.at("scene_dir"), bareFlange()));
        checked(controller.setPredictionGeometryProvider(clearable, collision::PredictionGeometryValidation::kProvider));
        const auto warmup_position = prefix.empty() ? initial.q : joint(request.at("start"));
        controller.reset(warmup_position);
        checked(controller.updateTarget(warmup_position));
        checked(controller.prepareStep()); // Initialize the query pool while holding the start configuration.
        auto sgr_config = config;
        sgr_config.reference_strategy = reference::ReferenceStrategy::kRegulate;
        std::unique_ptr<MicroiMPC> sgr_controller;
        if (options.stall_regulate)
        {
            sgr_controller = std::make_unique<MicroiMPC>();
            checked(sgr_controller->loadRobotModel(request.at("arm_urdf")));
            sgr_controller->model().setJointLimit(limits);
            {
                experiment::DampingFeedbackCostScope prepare_cost({options.damping_weight, 20, 100});
                checked(sgr_controller->configure(sgr_config));
                sgr_controller->capturePredictionForAudit(adaptive_damping);
            }
            checked(sgr_controller->loadScene(request.at("scene_dir"), bareFlange()));
            checked(sgr_controller->setPredictionGeometryProvider(
                clearable, collision::PredictionGeometryValidation::kProvider));
            sgr_controller->reset(initial.q);
        }
        OriginalGeometry original(request, config);
        for (const auto& item : cases)
        {
            if (!item.value("dangerous_goal", false)) continue;
            require(options.early_stop && !options.clear_environment_after_stall,
                    "dangerous goal run requires stop observation with environment checks enabled");
            const auto goal = joint(item.at("goal_rad"));
            Clearance endpoint;
            original.lowerBoundsAt(goal, endpoint);
            std::vector<cbf::CbfRow> rows;
            const auto online = checked(provider->queryClearance(original.query, goal, rows));
            require(insideLimits(limits, goal) && endpoint.environment < -kGeometryTolerance && endpoint.self >= 0
                    && std::isfinite(online) && online < -kGeometryTolerance, "dangerous endpoint screening failed");
        }
        const auto cpus = experiment::requestedQueryCpus(request);
        experiment::CallerAffinity affinity(request);
        experiment::CpuResidency residency(true, cpus, 660, &cancelled);
        const int query_workers = request.value("query_workers", 1);
        const int background_workers = query_workers - (request.value("query_caller_participates", false) ? 1 : 0);
        experiment::QueryRealtimeSchedule schedule(request, background_workers, "recording");
        std::vector<Trial> trials;
        trials.reserve(cases.size());
        for (std::size_t begin = 0; begin < cases.size(); begin += chain_length)
        {
            require(!cancelled, "benchmark cancelled");
            // Clear MPC and MIR state only between independent chains.
            configure(config);
            clearable->setEnvironmentEnabled(true);
            checked(controller.setPredictionGeometryProvider(clearable, collision::PredictionGeometryValidation::kProvider));
            if (sgr_controller)
            {
                experiment::DampingFeedbackCostScope prepare_cost({options.damping_weight, 20, 100});
                checked(sgr_controller->configure(sgr_config));
                sgr_controller->capturePredictionForAudit(adaptive_damping);
                checked(sgr_controller->setPredictionGeometryProvider(
                    clearable, collision::PredictionGeometryValidation::kProvider));
                sgr_controller->reset(initial.q);
            }
            controller.reset(initial.q);
            if (!prefix.empty())
                const_cast<estimation::StateEstimator&>(controller.estimator())
                    .setCommandState(initial.q, initial.v, initial.a);
            const auto end = std::min(begin + chain_length, cases.size());
            Playback playback(initial, maximum_cycles * (end - begin), options.continue_on_timeout, prefix);
            for (std::size_t i = begin; i < end && !cancelled; ++i)
            {
                const auto goal = joint(cases[i].at("goal_rad"));
                const bool dangerous = cases[i].value("dangerous_goal", false);
#ifdef MICROI_MPC_C12B_DEADLINE_OPTIMIZATION
                constexpr double tight_terminal_clearance_m = .010;
                constexpr double tight_terminal_trust_rad = .060;
                std::vector<cbf::CbfRow> ignored;
                const auto endpoint = provider->queryClearance(original.query, goal, ignored);
                const double close_gate = request.value("trial_tight_terminal_clearance_m", tight_terminal_clearance_m);
                experiment::setDeadlineTrialTrust(endpoint && endpoint.value >= 0 && endpoint.value < close_gate
                    ? tight_terminal_trust_rad : 0.);
#endif
                trials.push_back(execute(controller, config, *provider, *clearable, original.query,
                                         sgr_controller.get(), playback,
                                         goal, request, i + 1 == end, options, dangerous));
                if (cases.size() > 25)
                {
                    const auto& trial = trials.back();
                    std::cout << "Case " << cases[i].at("id") << ": " << trial.cycles.size() << " cycles, "
                              << (trial.failure.empty() ? "settled" : trial.failure);
                    if (!trial.failure.empty() && !trial.cycles.empty())
                    {
                        const auto& last = trial.cycles.back();
                        std::cout << " (last v=" << jointMaxAbsDiff(last.end.v, {})
                                  << ", a=" << jointMaxAbsDiff(last.end.a, {})
                                  << ", h=" << last.prediction_h << ", hold=" << trial.hold_switch_cycle << ')';
                    }
                    std::cout << std::endl;
                }
                if (!trials.back().failure.empty()) break;
            }
            for (std::size_t i = begin; cases.size() <= 25 && i < trials.size(); ++i)
            {
                const auto& trial = trials[i];
                std::cout << "Case " << cases[i].at("id") << ": " << trial.cycles.size() << " cycles, "
                          << (trial.failure.empty() ? "settled" : trial.failure) << std::endl;
            }
            trials.resize(end);
        }
        const auto scheduling = schedule.finish();
        const auto cpu_residency = residency.finish();
        require(scheduling.value("effective_before_restore", false) && scheduling.value("restore_errors", 1)==0 &&
                cpu_residency.value("threads_joined", false) && !cpu_residency.value("expired", true),
                "benchmark scheduling or residency verification failed");

        Json results = Json::array();
        for (std::size_t i = 0; i < trials.size(); ++i)
        {
            const auto& trial = trials[i];
            if (!trial.attempted)
            {
                results.push_back({{"id", cases[i].at("id")}, {"attempted", false}, {"passed", false},
                    {"failure", ""}, {"failure_phase", ""}, {"failed_cycle_work_ms", 0.0},
                    {"failed_cycle_budget_ms", 0.0}, {"settle_cycles", 0}, {"committed_cycles", 0},
                    {"observed_trajectory_s", 0.0}, {"original_audit", nullptr}, {"trace", Json::array()}});
                continue;
            }
            Json trace = Json::array();
            for (const auto& cycle : trial.cycles)
                trace.push_back({{"q", six(cycle.end.q)}, {"v", six(cycle.end.v)}, {"a", six(cycle.end.a)},
                    {"jerk", six(cycle.jerk)}, {"work_ms", cycle.work_ms}, {"budget_ms", cycle.budget_ms},
                    {"online_prediction_h_m", cycle.prediction_h}, {"geometry_iterations", cycle.geometry_iterations},
                    {"damping_weight", cycle.damping_weight}, {"solver_iterations", cycle.solver_iterations},
                    {"reused_feasible_seed", cycle.reused_feasible_seed},
                    {"preparation", cycle.preparation.report()},
                    {"predicted_goal_error_rad", finite(cycle.predicted_goal_error_rad)}});
            const auto sampled = audit(trial, limits, original, config.collision.safe_distance_m);
            const bool passed = trial.failure.empty() && sampled.at("passed") == true;
            Json brake;
            if (trial.braking_reference)
            {
                const auto& reference = *trial.braking_reference;
                brake = {{"target_rad", six(reference.target)}, {"duration_s", reference.duration_s},
                         {"minimum_h_m", finite(reference.minimum_h_m)}, {"geometry_samples", reference.geometry_samples}};
            }
            results.push_back({{"id", cases[i].at("id")}, {"attempted", true}, {"passed", passed},
                {"initial_command", {{"q", six(trial.start.q)}, {"v", six(trial.start.v)}, {"a", six(trial.start.a)}}},
                {"first_packet_seq", trial.first_sequence},
                {"failure", !passed && trial.failure.empty() ? "original geometry audit failed" : trial.failure},
                {"failure_phase", !passed && trial.failure.empty() ? "original_geometry" : trial.phase},
                {"failed_cycle_work_ms", trial.failed_ms}, {"failed_cycle_budget_ms", trial.failed_budget_ms},
                {"failed_preparation", trial.failed_preparation ? trial.failed_preparation->report() : Json(nullptr)},
                {"deadline_retries", trial.deadline_retries}, {"paused_queue_admissions", trial.paused_queue_admissions},
                {"settle_cycles", trial.final_settle_count}, {"committed_cycles", trial.cycles.size()},
                {"stall_trigger_cycle", trial.stall_trigger_cycle}, {"hold_switch_cycle", trial.hold_switch_cycle},
                {"independent_stop_cycle", trial.independent_stop_cycle},
                {"braking_reference", brake},
                {"observed_trajectory_s", trial.cycles.size()*kPeriod}, {"original_audit", sampled}, {"trace", trace}});
            std::cout << "Geometry audit " << cases[i].at("id") << ": " << sampled.at("samples") << " samples" << std::endl;
        }
        return {{"transport", "paced_recording"},
                {"chain_length", chain_length},
                {"timeout_policy", options.continue_on_timeout ? "observe_and_continue" : "abort"},
                {"adaptive_damping", adaptive_damping}, {"maximum_damping_weight", options.damping_weight},
                {"rows_per_link", request.at("rows_per_link")}, {"self_row_capacity", request.at("self_row_capacity")},
                {"bspline_row_capacity", config.cbf.max_rows},
                {"damping_endpoint_cycles", options.endpoint_cycles}, {"damping_first_knot_cycles", options.first_knot_cycles},
                {"early_stop", options.early_stop}, {"stop_dwell_cycles", options.stop_dwell_cycles},
                {"hold_on_stall", options.hold_on_stall}, {"brake_on_stall", options.brake_on_stall},
                {"independent_stop", options.independent_stop},
                {"hold_confirmation_cycles", options.hold_confirmation_cycles}, {"hold_progress_rad", options.hold_progress_rad},
                {"stop_drift_rad", options.stop_drift_rad}, {"stop_acceleration_rad_s2", options.stop_acceleration_rad_s2},
                {"qp_cap", config.mpc.max_solver_iterations}, {"horizon", config.mpc.horizon}, {"control_period_s", kPeriod},
                {"segment_samples", 4}, {"clocked_fifo_packets", 3}, {"work_cap_ms", 32},
                {"candidate_row_hold_cycles", candidate_row_hold},
                {"candidate_row_min_budget_ms", candidate_row_min_budget_ms},
                {"query_thread_timing", request.value("query_thread_timing", false)},
                {"eager_geometry_correction", request.value("latency_eager_correction", false)},
                {"primal_check_after", config.mpc.hpipm_primal_check_after},
                {"query_workers", query_workers}, {"query_affinity_cpus", cpus},
                {"query_schedule", scheduling}, {"cpu_residency", cpu_residency}, {"results", results}};
    }
}

int main(int argc, char** argv)
{
    try
    {
        std::signal(SIGINT, [](int) { cancelled.store(true); });
        std::signal(SIGTERM, [](int) { cancelled.store(true); });
        mora::SetLoggerLevel(mora::LogLevel::kSilence);
        require(argc >= 4, "usage: c12b_safe_goal_benchmark sample|sample-dangerous|run|screen-segments REQUEST OUTPUT [args]");
        std::ifstream input(argv[2]);
        const auto request = Json::parse(input);
        const auto& horizon = request.at("horizon");
        require(request.at("robot_transport") == "disabled" && !request.contains("controller_ip") &&
                !request.contains("feedback_control") && (horizon == 24 || horizon == 28 || horizon == 32) &&
                request.at("segment_samples") == 4 && request.at("safe_distance_m") == .03,
                "requires the offline C12B QP12 reference configuration");
        auto config = experiment::targetSequenceConfig(request);
        const auto strategy = request.value("reference_strategy", std::string("mir"));
        if (strategy == "regulate")
            config.reference_strategy = reference::ReferenceStrategy::kRegulate;
        else if (strategy != "mir")
            throw std::runtime_error("reference_strategy must be mir or regulate");
        Json output;
        if (std::string_view(argv[1]) == "sample" && (argc == 7 || argc == 8))
            output = sample(request, config, std::stoul(argv[4]), std::stoi(argv[5]), std::stoi(argv[6]),
                            argc == 8 ? std::stoi(argv[7]) : 1);
        else if (std::string_view(argv[1]) == "sample-dangerous" && argc >= 6 && argc <= 8)
        {
            const auto count = argc >= 7 ? std::stoi(argv[6]) : 10;
            Json previous;
            if (argc == 8)
            {
                std::ifstream file(argv[7]);
                previous = Json::parse(file);
            }
            output = sample(request, config, std::stoul(argv[4]), count, std::stoi(argv[5]), 1, true,
                            argc == 8 ? &previous : nullptr);
        }
        else if (std::string_view(argv[1]) == "screen-segments" && argc == 5)
        {
            std::ifstream segments(argv[4]);
            output = screenReplacementSegments(request, config, Json::parse(segments));
        }
        else if (std::string_view(argv[1]) == "run" && (argc == 5 || argc == 6))
        {
            std::ifstream dataset(argv[4]);
            const auto options = argc == 6 ? RunOptions::parse(argv[5]) : RunOptions{};
            require(!options.brake_on_stall || config.reference_strategy == reference::ReferenceStrategy::kMir,
                    "braking reference mode requires MIR tracking");
            output = run(request, config, Json::parse(dataset), options);
        }
        else throw std::runtime_error("invalid offline benchmark invocation");
        std::ofstream file(argv[3]);
        file << output.dump(2) << '\n';
        require(bool(file), "could not write benchmark evidence");
        return cancelled ? 130 : 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
