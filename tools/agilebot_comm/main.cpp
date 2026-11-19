// Bounded, precomputed MIR communication test and explicit scene reset.
// Neither path loads collision geometry or runs MPC.
// Independent actions may use audited rest feedback; it is not an accepted command.
#include "packet_pacer.h"
#include <microi_mpc/reference/mir_p2p.h>
#include <microi_mpc/reference/nominal_reference.h>
#include <microi_mpc/robot_model/robot_model_adapter.h>
#include <microi_mpc/transport/agilebot_client.h>
#include <microi_mpc/transport/recording_transport.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using microi_mpc::JointPosition;
using microi_mpc::reference::MirFrame;
using microi_mpc::transport::RealtimeCommand;

namespace
{
    constexpr double kDt = .001;
    constexpr double kRadians = 3.14159265358979323846 / 180;
    constexpr std::size_t kStartupSamples = 1008;
    volatile std::sig_atomic_t cancelled = 0;
    void cancel(int) { cancelled = 1; }
    void require(bool ok, const std::string& message)
    {
        if (!ok) throw std::runtime_error(message);
    }
    double number(const Json& value)
    {
        require(value.is_number(), "expected a finite number");
        const double result = value.get<double>();
        require(std::isfinite(result), "expected a finite number");
        return result;
    }
    double unixNow()
    {
        return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    }
    JointPosition joints(const Json& values)
    {
        require(values.is_array() && values.size() == 6, "need six start command positions in radians");
        JointPosition result{};
        for (std::size_t j = 0; j < 6; ++j) result[j] = number(values.at(j));
        return result;
    }
    auto six(const JointPosition& q) { return std::vector<double>(q.begin(), q.begin() + 6); }
    std::vector<RealtimeCommand> packetFor(const std::vector<MirFrame>& frames, std::size_t offset,
                                           std::size_t packet_size, bool zero_wire_time)
    {
        std::vector<RealtimeCommand> packet(packet_size);
        const auto seq = static_cast<std::uint32_t>(offset / packet_size);
        const bool last = offset + packet_size == frames.size();
        for (std::size_t i = 0; i < packet_size; ++i)
        {
            auto& point = packet[i];
            const auto& frame = frames[offset + i];
            point.position = frame.position;
            point.velocity = frame.velocity;
            point.acceleration = frame.acceleration;
            // The public SDK example leaves this wire field at zero. The
            // analytic command and CSV retain their fixed 1 ms sample axis.
            point.time_from_start_s = zero_wire_time ? 0 : frame.time_s;
            point.seq = seq;
            point.last_fragment = last && i + 1 == packet_size;
        }
        return packet;
    }
    void checkFresh(const Json& input)
    {
        const std::string source = input.at("command_source");
        const bool feedback_test = source == "stationary_servo_feedback_test_only";
        const bool feedback_reset = source == "stationary_servo_feedback_scene_reset";
        const bool feedback_start = feedback_test || feedback_reset;
        require(feedback_start || source == "operator_observed_accepted_command_at_rest", "unsupported start source");
        if (feedback_start)
            require(input.at("schema") == (feedback_reset ? "microimpc.agilebot-scene-reset-request.v1" :
                                                          "microimpc.agilebot-comm-request.v1"),
                    "feedback source does not match the independent action");
        const double age = unixNow() - number(input.at(feedback_start ? "start_observed_unix_s" : "command_observed_unix_s"));
        require(age >= 0 && age <= 30, "start observation must be <=30 s old; observe it again");
        require(input.at("control_status") == 1, "controller must be ENGAGED_S before trajectory TCP");
        if (feedback_start)
        {
            // The operator selects this independent action, including scene reset.
            // Do not relabel feedback as an accepted command or use this path
            // to initialize the product MPC/RealtimeLoop command state.
            require(input.at("start_source") == "stationary-feedback", "feedback start must be explicitly selected");
            const auto& evidence = input.at("feedback_initialization");
            for (const char* key : {"rest_status_before", "rest_status_after"})
            {
                const auto& status = evidence.at(key);
                require(status.at("control") == 1 && status.at("servo") == 1 && status.at("robot") == 0,
                        "feedback start requires ENGAGED_S / SERVO_IDLE / ROBOT_IDLE");
            }
            const auto& samples = evidence.at("samples");
            require(samples.is_array() && samples.size() >= 6 && samples.size() <= 16, "need bounded rest observations");
            JointPosition low = joints(samples.front().at("q_rad")), high = low;
            double previous_time = 0;
            for (const auto& sample : samples)
            {
                const auto q = joints(sample.at("q_rad"));
                const double time = number(sample.at("observed_unix_s"));
                require(time >= previous_time && time <= unixNow(), "invalid rest observation time");
                previous_time = time;
                for (std::size_t j = 0; j < 6; ++j)
                {
                    low[j] = std::min(low[j], q[j]);
                    high[j] = std::max(high[j], q[j]);
                }
            }
            const double span = previous_time - number(samples.front().at("observed_unix_s"));
            require(span >= .5 && span <= 3, "rest observations must span 0.5..3 s");
            require(std::abs(previous_time - number(input.at("start_observed_unix_s"))) <= 1e-6,
                    "feedback freshness must use the last observation");
            const auto start = joints(input.at("start_rad")), last = joints(samples.back().at("q_rad"));
            for (std::size_t j = 0; j < 6; ++j)
                require(high[j] - low[j] <= .01 * kRadians && std::abs(start[j] - last[j]) <= 1e-12,
                        "feedback moved or start differs from the last feedback");
        }
    }
}

int main(int argc, char** argv)
{
    std::signal(SIGINT, cancel);
    std::signal(SIGTERM, cancel);
    if (argc != 3)
    {
        std::cerr << "Usage: agilebot_comm_test REQUEST_JSON OUTPUT_DIRECTORY\n";
        return 2;
    }
    const std::string directory = argv[2];
    Json result{{"schema", "microimpc.agilebot-comm-result.v1"}, {"passed", false},
                {"tcp_opened", false}, {"collision_checked", false}, {"mpc_used", false},
                {"sent_packets", 0}, {"motion_packets_sent", 0}, {"acknowledged_packets", 0}, {"stop_requested", false},
                {"stop_acknowledged", false}, {"physical_arrival_verified", false},
                {"trajectory_rpc_requested", false}, {"trajectory_rpc_entered", false},
                {"trajectory_rpc_exited", false}};
    std::unique_ptr<microi_mpc::transport::AgilebotRealtimeClient> client;
    bool active = false;
    int exit_code = 1;
    std::ofstream trace(directory + "/packets.jsonl");
    try
    {
        require(trace.good(), "cannot open packet trace");
        std::ifstream source(argv[1]);
        const auto input = Json::parse(source);
        const bool reset = input.at("schema") == "microimpc.agilebot-scene-reset-request.v1";
        require(reset || input.at("schema") == "microimpc.agilebot-comm-request.v1", "unknown request schema");
        if (reset) result["schema"] = "microimpc.agilebot-scene-reset-result.v1";
        const std::string transport = input.at("transport");
        const bool recording = transport == "recording";
        require(recording || transport == "agilebot" || transport == "mock", "unknown transport");
        const std::string operation = input.at("operation");
        require(reset ? operation == "reset" : operation == "move" || operation == "hold", "unknown operation");
        result["operation"] = operation;
        const bool moving = reset || operation == "move";
        const std::string wire_profile = input.value("wire_profile", std::string("native16"));
        require(wire_profile == "native16" || wire_profile == "sdk10", "unknown wire profile");
        const bool sdk_hold = wire_profile == "sdk10";
        require(!sdk_hold || !moving, "sdk10 is a stationary hold diagnostic only");
        const std::size_t packet_size = sdk_hold ? 10 : 16;
        const std::string schedule = input.value("send_schedule", std::string("paced"));
        require(schedule == "paced" || schedule == "burst", "unknown send schedule");
        const double ack_timeout_ms = input.contains("ack_timeout_ms") ? number(input.at("ack_timeout_ms")) : 20;
        require(ack_timeout_ms >= 20 && ack_timeout_ms <= 200, "communication-test ACK timeout must be 20..200 ms");
        require(!reset || (wire_profile == "native16" && schedule == "paced" && ack_timeout_ms == 20),
                "scene reset requires native16, paced sending and 20 ms data ACKs");
        const bool paced = !recording && schedule == "paced";
        result.update({{"send_schedule", schedule}, {"send_pacing_active", paced},
                       {"send_pacing_clock", paced ? "fixed_epoch_after_prefill" : "none"},
                       {"startup_prefill_packets", paced ? 2 : 0}, {"ack_timeout_ms", ack_timeout_ms},
                       {"ack_over_20ms", 0}, {"maximum_ack_ms", nullptr}});
        const auto start = joints(input.at("start_rad"));
        const std::string start_source = input.value("command_source", std::string("offline_synthetic"));
        const bool feedback_test = start_source == "stationary_servo_feedback_test_only";
        const bool feedback_reset = start_source == "stationary_servo_feedback_scene_reset";
        const bool feedback_start = feedback_test || feedback_reset;
        require(!reset || !feedback_test, "scene reset requires its own feedback source and rest evidence");
        require(reset || !feedback_reset, "scene reset feedback source requires the scene reset request");
        result["start_basis"] = start_source;
        if (feedback_start) result["previous_command_continuity_verified"] = false;
        int axis = 0;
        double delta = 0;
        JointPosition goal = start;
        if (reset)
        {
            goal = joints(input.at("goal_rad"));
            std::ifstream targets(input.at("target_file").get<std::string>());
            const auto declared = joints(Json::parse(targets).at("start"));
            for (std::size_t j = 0; j < 6; ++j)
                require(goal[j] == declared[j], "reset goal differs from the declared scene start");
            result["target_file"] = input.at("target_file");
        }
        else
        {
            require(input.at("axis").is_number_integer(), "axis must be an integer");
            axis = input.at("axis");
            delta = number(input.at("delta_deg"));
            require(axis >= 1 && axis <= 6 && std::abs(delta) <= .5, "axis 1..6 and |delta|<=0.5 deg required");
            require(!moving || std::abs(delta) >= .001, "moving delta must be nonzero");
            if (moving) goal[axis - 1] += delta * kRadians;
        }
        microi_mpc::robot_model::RobotModelAdapter adapter;
        const auto loaded = adapter.loadFromUrdf(input.at("urdf").get<std::string>());
        require(bool(loaded), "C12B model load: " + loaded.message);
        auto limits = adapter.jointLimit();
        require(limits.dof == 6, "need a six-axis model");
        for (std::size_t j = 0; j < 6; ++j)
        {
            require(start[j] >= limits.position_min[j] && start[j] <= limits.position_max[j] &&
                    goal[j] >= limits.position_min[j] && goal[j] <= limits.position_max[j], "start/goal outside joint limits");
            limits.velocity_max[j] = std::min(limits.velocity_max[j], (reset ? 5 : 1) * kRadians);
            limits.acceleration_max[j] = std::min(limits.acceleration_max[j], (reset ? 10 : 2) * kRadians);
            limits.jerk_max[j] = std::min(limits.jerk_max[j], (reset ? 50 : 10) * kRadians);
        }
        const std::size_t maximum_samples = reset ? 60000 : 10000;
        std::vector<MirFrame> frames(kStartupSamples);
        for (auto& frame : frames) frame.position = start;
        Json reset_segments = Json::array();
        if (moving)
        {
            // Keep absolute joint coordinates and the declared final command.
            // Large independent resets stop at evenly spaced joint targets;
            // every MIR leg retains the original <=180-degree displacement.
            double maximum_displacement = 0;
            for (std::size_t j = 0; j < 6; ++j)
                maximum_displacement = std::max(maximum_displacement, std::abs(goal[j] - start[j]));
            const auto leg_count = reset ? std::max<std::size_t>(1, static_cast<std::size_t>(
                std::ceil(maximum_displacement / (180 * kRadians)))) : 1;
            JointPosition leg_start = start;
            microi_mpc::reference::MirPlanOptions options;
            options.dt = kDt;
            options.speed_scale = 1;
            options.minimum_duration_s = 2;
            options.hold_seconds = .256;
            for (std::size_t leg = 1; leg <= leg_count; ++leg)
            {
                JointPosition leg_goal = goal;
                if (leg < leg_count)
                    for (std::size_t j = 0; j < 6; ++j)
                        leg_goal[j] = start[j] + (goal[j] - start[j]) * (static_cast<double>(leg) / leg_count);
                double leg_displacement = 0;
                for (std::size_t j = 0; j < 6; ++j)
                    leg_displacement = std::max(leg_displacement, std::abs(leg_goal[j] - leg_start[j]));
                require(!reset || leg_displacement <= 180 * kRadians + 1e-12,
                        "scene reset segment displacement exceeds 180 deg");
                const std::size_t first_sample = frames.size();
                const auto plan = microi_mpc::reference::mirPlanStates({leg_start, leg_goal}, limits, options);
                require(bool(plan), "MIR plan: " + plan.message);
                require(plan.value.size() > 2 && plan.value.size() < maximum_samples, "unexpected MIR plan size");
                for (std::size_t j = 0; j < 6; ++j)
                    require(std::abs(plan.value.front().position[j] - leg_start[j]) < 1e-10 &&
                            std::abs(plan.value.front().velocity[j]) < 1e-10 &&
                            std::abs(plan.value.front().acceleration[j]) < 1e-10,
                            "MIR segment must start at its declared target at rest");
                for (std::size_t i = 1; i < plan.value.size(); ++i)
                {
                    const auto& frame = plan.value[i];
                    if (std::abs(frame.time_s - i * kDt) > 1e-9)
                    {
                        // MIR retains an exact, possibly fractional final time.
                        // Only discard it when both it and its predecessor are at rest.
                        require(i + 1 == plan.value.size(), "nonuniform interior MIR sample");
                        for (std::size_t j = 0; j < 6; ++j)
                            require(std::abs(frame.position[j] - leg_goal[j]) < 1e-10 &&
                                    std::abs(frame.velocity[j]) < 1e-10 && std::abs(frame.acceleration[j]) < 1e-10 &&
                                    std::abs(plan.value[i - 1].position[j] - leg_goal[j]) < 1e-10 &&
                                    std::abs(plan.value[i - 1].velocity[j]) < 1e-10 &&
                                    std::abs(plan.value[i - 1].acceleration[j]) < 1e-10,
                                    "cannot discard a moving fractional sample");
                        break;
                    }
                    for (std::size_t j = 0; j < 6; ++j)
                        require(std::isfinite(frame.position[j]) &&
                                frame.position[j] >= std::min(leg_start[j], leg_goal[j]) - 1e-10 &&
                                frame.position[j] <= std::max(leg_start[j], leg_goal[j]) + 1e-10,
                                "sample leaves declared segment interval");
                    frames.push_back(frame);
                    require(frames.size() < maximum_samples,
                            reset ? "scene reset duration must be below sixty seconds" : "test duration must be below ten seconds");
                }
                for (std::size_t j = 0; j < 6; ++j)
                    require(std::abs(frames.back().position[j] - leg_goal[j]) < 1e-10 &&
                            std::abs(frames.back().velocity[j]) < 1e-10 && std::abs(frames.back().acceleration[j]) < 1e-10,
                            "MIR segment must finish at its target at rest");
                if (reset)
                    reset_segments.push_back({{"index", leg - 1}, {"start_rad", six(leg_start)},
                        {"goal_rad", six(leg_goal)}, {"maximum_displacement_deg", leg_displacement / kRadians},
                        {"first_sample_index", first_sample}, {"last_sample_index", frames.size() - 1}});
                leg_start = leg_goal;
            }
        }
        MirFrame rest;
        rest.position = goal;
        while (frames.size() % packet_size) frames.push_back(rest);
        require(frames.size() < maximum_samples,
                reset ? "scene reset duration must be below sixty seconds" : "test duration must be below ten seconds");
        microi_mpc::reference::NominalWindow window;
        window.dt = kDt;
        double maximum_ratio = 0;
        for (std::size_t i = 0; i < frames.size(); ++i)
        {
            auto& frame = frames[i];
            frame.time_s = i * kDt;
            for (std::size_t j = 0; j < 6; ++j)
            {
                const double low = std::min(start[j], goal[j]), high = std::max(start[j], goal[j]);
                require(std::isfinite(frame.position[j]) && frame.position[j] >= low - 1e-10 &&
                        frame.position[j] <= high + 1e-10, "sample leaves declared joint motion interval");
                maximum_ratio = std::max({maximum_ratio, std::abs(frame.velocity[j]) / limits.velocity_max[j],
                    std::abs(frame.acceleration[j]) / limits.acceleration_max[j], std::abs(frame.jerk[j]) / limits.jerk_max[j]});
            }
            window.samples.push_back(microi_mpc::reference::toNominalState(frame));
        }
        const auto validation = microi_mpc::reference::ReferenceValidator{}.validateWindow(window, limits);
        require(validation.ok(), "sample state/limit check: " + validation.message);
        require(maximum_ratio <= 1 + 1e-8, "sample exceeds conservative test derivative limits");
        for (std::size_t j = 0; j < 6; ++j)
            require(std::abs(frames.back().position[j] - goal[j]) < 1e-10 &&
                    std::abs(frames.back().velocity[j]) < 1e-10 && std::abs(frames.back().acceleration[j]) < 1e-10,
                    "last sample is not the goal at rest");
        std::ofstream csv(directory + "/command_1ms.csv");
        csv << std::setprecision(17) << "time_s";
        for (const auto* field : {"q", "v", "a", "j"})
            for (int j = 1; j <= 6; ++j) csv << ',' << field << j;
        csv << '\n';
        for (const auto& frame : frames)
        {
            csv << frame.time_s;
            for (const auto* q : {&frame.position, &frame.velocity, &frame.acceleration, &frame.jerk})
                for (std::size_t j = 0; j < 6; ++j) csv << ',' << (*q)[j];
            csv << '\n';
        }
        csv.close();
        require(csv.good(), "cannot save complete precomputed command");
        result.update({{"transport", transport}, {"operation", operation},
            {"start_rad", six(start)}, {"goal_rad", six(goal)}, {"axis", axis},
            {"delta_deg", moving ? delta : 0}, {"samples", frames.size()}, {"planned_packets", frames.size() / packet_size},
            {"wire_profile", wire_profile}, {"points_per_packet", packet_size},
            {"wire_point_time_mode", sdk_hold ? "zero_reserved" : "relative_1ms"},
            {"sample_s", kDt}, {"duration_s", frames.size() * kDt}, {"maximum_test_limit_ratio", maximum_ratio}});
        if (reset)
        {
            result["axis"] = nullptr;
            result["delta_deg"] = nullptr;
            result["derivative_caps_deg"] = {{"velocity", 5}, {"acceleration", 10}, {"jerk", 50}};
            result["reset_kind"] = "scene_initial_joint_pose; not mechanical homing or encoder zeroing";
            result["reset_segment_count"] = reset_segments.size();
            result["reset_segments"] = reset_segments;
            result["reset_segment_policy"] = "absolute joint-space subdivisions; rest at each intermediate target; one wire stream";
        }
        const auto first_payload = microi_mpc::transport::encodeTrajectorySegment(
            packetFor(frames, 0, packet_size, sdk_hold), microi_mpc::transport::JointWireUnit::Radians);
        const auto first_frame = microi_mpc::transport::frameTcp(first_payload, false);
        std::ofstream capture(directory + "/first_packet.bin", std::ios::binary);
        capture.write(first_frame.data(), static_cast<std::streamsize>(first_frame.size()));
        capture.close();
        require(capture.good(), "cannot save first packet before opening robot connection");
        result["first_packet_bytes"] = first_frame.size();
        microi_mpc::transport::RecordingTransport recorder;
        microi_mpc::transport::RealtimeTransport* bus = &recorder;
        if (!recording)
        {
            const std::string ip = input.at("controller_ip");
            const int port = input.at("tcp_port");
            if (transport == "mock")
                require(ip == "127.0.0.1" && port > 0 && port <= 65535, "mock must use loopback");
            else
            {
                require(ip == "10.27.1.2" && port == 5604, "C12B test is bound to 10.27.1.2:5604");
            }
            if (transport == "agilebot" || feedback_start) checkFresh(input);
            microi_mpc::transport::AgilebotClientConfig config;
            config.controller_ip = ip;
            config.tcp_port = static_cast<std::uint16_t>(port);
            config.ack_timeout_s = ack_timeout_ms * .001;
            // Cabinet mode is entered by the SDK-compatible RPC handshake,
            // not by an unverified button in the web application.
            config.use_rpc = transport == "agilebot" || input.value("mock_use_rpc", false);
            if (transport == "mock" && config.use_rpc)
            {
                const int rpc_port = input.at("rpc_port");
                require(rpc_port > 0 && rpc_port <= 65535, "invalid loopback RPC port");
                config.rpc_port = static_cast<std::uint16_t>(rpc_port);
            }
            result["trajectory_rpc_requested"] = config.use_rpc;
            client = std::make_unique<microi_mpc::transport::AgilebotRealtimeClient>(config);
            auto status = client->connect();
            require(bool(status), "connect: " + status.message);
            require(!cancelled, "cancelled before TCP open");
            if (transport == "agilebot" || feedback_start) checkFresh(input);
            // On a failed combined handshake TCP may have opened and closed.
            // Keep its state unknown instead of claiming no connection existed.
            result["tcp_opened"] = nullptr;
            const auto enter_started = Clock::now();
            status = client->enterTrajectoryControl();
            result["enter_wall_ms"] = std::chrono::duration<double, std::milli>(Clock::now() - enter_started).count();
            require(bool(status), "enter trajectory RPC/TCP: " + status.message);
            result["trajectory_rpc_entered"] = config.use_rpc;
            active = true;
            result["tcp_opened"] = true;
            bus = client.get();
        }
        const auto began = Clock::now();
        auto previous_send = began;
        const auto packet_period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(packet_size * kDt));
        microi_mpc_comm::PacketPacer pacer(packet_period);
        for (std::size_t offset = 0; offset < frames.size(); offset += packet_size)
        {
            require(!cancelled, "cancelled; requesting category-2 stop");
            const auto packet = packetFor(frames, offset, packet_size, sdk_hold);
            const auto seq = static_cast<std::uint32_t>(offset / packet_size);
            const bool last = offset + packet_size == frames.size();
            const auto pacing_started = Clock::now();
            if (paced && seq >= 2)
            {
                // Keep one epoch: actual wakeup overhead must not move every
                // later release and consume the controller's prefill margin.
                const auto release = pacer.release(seq);
                while (Clock::now() < release)
                {
                    require(!cancelled, "cancelled during pacing; requesting category-2 stop");
                    std::this_thread::sleep_until(std::min(release, Clock::now() + std::chrono::milliseconds(2)));
                }
            }
            const auto send_started = Clock::now();
            if (paced && seq >= 2)
                require(!pacer.expired(seq, send_started), "packet release missed a complete slot; stopping without catch-up burst");
            const double send_interval_ms = seq == 0 ? 0 : std::chrono::duration<double, std::milli>(send_started - previous_send).count();
            previous_send = send_started;
            pacer.sent(seq, send_started);
            const auto sent = bus->sendSegment(packet);
            require(bool(sent), "send seq=" + std::to_string(seq) + ": " + sent.message);
            result["sent_packets"] = seq + 1;
            const bool contains_motion = std::any_of(packet.begin(), packet.end(), [&](const auto& point) {
                for (std::size_t j = 0; j < 6; ++j)
                    if (point.position[j] != start[j] || point.velocity[j] != 0 || point.acceleration[j] != 0) return true;
                return false;
            });
            if (contains_motion) result["motion_packets_sent"] = result["motion_packets_sent"].get<int>() + 1;
            Json entry{{"seq", seq}, {"last_fragment", last}, {"points", packet_size},
                       {"send_elapsed_ms", std::chrono::duration<double, std::milli>(send_started - began).count()},
                       {"send_interval_ms", send_interval_ms},
                       {"pacing_wait_ms", std::chrono::duration<double, std::milli>(send_started - pacing_started).count()}};
            if (paced && seq >= 2)
                entry.update({{"scheduled_send_elapsed_ms", std::chrono::duration<double, std::milli>(pacer.release(seq) - began).count()},
                              {"send_release_lateness_ms", std::chrono::duration<double, std::milli>(send_started - pacer.release(seq)).count()}});
            if (!last)
            {
                const auto before = Clock::now();
                const auto ack = bus->waitAck(seq);
                const double elapsed = std::chrono::duration<double, std::milli>(Clock::now() - before).count();
                entry.update({{"ack_ms", elapsed}, {"ack_ok", bool(ack)}, {"error", ack.message}});
                trace << entry.dump() << '\n';
                if (!ack) result["failed_ack_ms"] = elapsed;
                require(bool(ack), "ACK seq=" + std::to_string(seq) + ": " + ack.message);
                result["acknowledged_packets"] = seq + 1;
                result["maximum_ack_ms"] = result["maximum_ack_ms"].is_null() ? elapsed :
                    std::max(result["maximum_ack_ms"].get<double>(), elapsed);
                if (elapsed > 20) result["ack_over_20ms"] = result["ack_over_20ms"].get<int>() + 1;
            }
            else trace << entry.dump() << '\n';
        }
        if (!recording)
        {
            // ACK means queued, not physically executed. Keep TCP for an extra
            // complete test duration after the final send; this is a bounded
            // drain allowance, not execution feedback or an arrival proof.
            const double drain_s = frames.size() * kDt + .25;
            const auto end = Clock::now() + std::chrono::duration<double>(drain_s);
            while (Clock::now() < end)
            {
                require(!cancelled, "cancelled during drain; requesting category-2 stop");
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            result["drain_allowance_s"] = drain_s;
            const auto status = client->exitTrajectoryControl();
            // exitTrajectoryControl closes TCP even when its RPC is rejected.
            active = false;
            result["trajectory_rpc_exited"] = client->config().use_rpc && bool(status);
            result["trajectory_exit_error"] = status.message;
            require(bool(status), "exit trajectory: " + status.message);
        }
        result["wall_s"] = std::chrono::duration<double>(Clock::now() - began).count();
        result["passed"] = true;
        exit_code = 0;
    }
    catch (const std::exception& error)
    {
        result["error"] = error.what();
        if (active && client)
        {
            result["stop_requested"] = true;
            const auto stop_started = Clock::now();
            const auto stopped = client->sendStop();
            result["stop_ack_wait_ms"] = std::chrono::duration<double, std::milli>(Clock::now() - stop_started).count();
            result["stop_acknowledged"] = bool(stopped);
            result["stop_error"] = stopped.message;
            // Explicit exit prevents the destructor from issuing another stop.
            const auto exited = client->exitTrajectoryControl();
            result["trajectory_rpc_exited"] = client->config().use_rpc && bool(exited);
            result["trajectory_exit_error"] = exited.message;
            active = false;
        }
        exit_code = cancelled ? 130 : 1;
    }
    if (client) static_cast<void>(client->disconnect());
    trace.close();
    std::ofstream output(directory + "/result.json");
    output << result.dump(2) << '\n';
    std::cout << result.dump(2) << '\n';
    if (!output.good()) return 1;
    return exit_code;
}
