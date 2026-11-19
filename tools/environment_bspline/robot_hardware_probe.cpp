// Offline comparison of the actual MORA adapter against cabinet FK captures.
// This program creates no transport, socket, execution loop or robot command.
#include <microi_mpc/robot_model/robot_model_adapter.h>
#include <microi_mpc/runtime/realtime_loop.h>
#include <microi_mpc/transport/recording_transport.h>
#include <microi_mpc/collision/scene_loader.h>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>

#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>

using Json = nlohmann::json;

namespace
{
    Json read(const char* path)
    {
        std::ifstream stream(path);
        if (!stream) throw std::invalid_argument(std::string("cannot read ") + path);
        return Json::parse(stream);
    }
    void require(bool condition, const char* message)
    {
        if (!condition) throw std::invalid_argument(message);
    }
    std::string sha256(const char* path)
    {
        std::ifstream stream(path, std::ios::binary);
        require(stream.good(), "cannot hash input");
        std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> context(EVP_MD_CTX_new(), EVP_MD_CTX_free);
        require(context && EVP_DigestInit_ex(context.get(), EVP_sha256(), nullptr) == 1, "SHA-256 init");
        std::array<char, 65536> bytes{};
        while (stream.read(bytes.data(), bytes.size()) || stream.gcount())
            require(EVP_DigestUpdate(context.get(), bytes.data(), stream.gcount()) == 1, "SHA-256 update");
        require(stream.eof(), "cannot read hash input");
        unsigned char digest[EVP_MAX_MD_SIZE];
        unsigned int size = 0;
        require(EVP_DigestFinal_ex(context.get(), digest, &size) == 1, "SHA-256 final");
        std::ostringstream out;
        for (unsigned int i = 0; i < size; ++i) out << std::hex << std::setw(2) << std::setfill('0') << int(digest[i]);
        return out.str();
    }
}

int main(int argc, char** argv)
{
    if (argc != 5 && argc != 6)
    {
        std::cerr << "Usage: robot_hardware_probe URDF HARDWARE_PROFILE FK_CAPTURE OUTPUT_JSON [VIRTUAL_SCENE]\n";
        return 2;
    }
    Json result{{"passed", false}, {"read_only", true},
                {"trajectory_tcp_opened", false}, {"robot_motion_commanded", false},
                {"scope", "offline MORA FK/limits against cabinet captures and synthetic recording-only MIR/MPC/send-chain check"}};
    try
    {
        result.update({{"urdf_sha256", sha256(argv[1])}, {"hardware_profile_sha256", sha256(argv[2])},
                       {"fk_capture_sha256", sha256(argv[3])}});
        const auto profile = read(argv[2]);
        const auto capture = read(argv[3]);
        require(profile.at("schema") == "microimpc.agilebot-hardware.v1", "unsupported hardware profile");
        microi_mpc::robot_model::RobotModelAdapter adapter;
        const auto loaded = adapter.loadFromUrdf(argv[1]);
        if (!loaded) throw std::runtime_error(loaded.message);
        const auto& limits = adapter.jointLimit();
        require(limits.dof == adapter.dof() && limits.dof == profile.at("limits").at("dof"),
                "loaded model/controller axis count differs");
        for (const auto& pair : {
                 std::pair<const char*, const microi_mpc::JointPosition*>{"position_min", &limits.position_min},
                 {"position_max", &limits.position_max}, {"velocity_max", &limits.velocity_max},
                 {"acceleration_max", &limits.acceleration_max}, {"jerk_max", &limits.jerk_max}})
            for (std::size_t axis = 0; axis < limits.dof; ++axis)
                require(std::abs((*pair.second)[axis] - profile.at("limits").at(pair.first).at(axis).get<double>()) < 1e-9,
                        "imported model/controller joint limits differ");
        double maximum_position = 0, maximum_rotation = 0, maximum_mapping = 0;
        Json comparisons = Json::array();
        for (const auto& sample : capture.at("poses"))
        {
            microi_mpc::JointPosition command{};
            for (std::size_t axis = 0; axis < limits.dof; ++axis) command[axis] = sample.at("q_rad").at(axis);
            const auto model = adapter.commandToModel(command);
            mora::JointArray joints(static_cast<Eigen::Index>(limits.dof));
            for (std::size_t axis = 0; axis < limits.dof; ++axis)
            {
                joints[static_cast<Eigen::Index>(axis)] = model[axis];
                maximum_mapping = std::max(maximum_mapping, std::abs(model[axis] - command[axis]));
            }
            const auto actual = adapter.moraRobot()->ComputeFK(joints);
            const auto& values = sample.at("controller_pose_mm_zyx_deg");
            Eigen::Vector3d position;
            for (std::size_t axis = 0; axis < 3; ++axis) position[axis] = values.at(axis).get<double>() * .001;
            constexpr double radians = 3.14159265358979323846 / 180;
            const Eigen::Matrix3d rotation = (
                Eigen::AngleAxisd(values.at(3).get<double>() * radians, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(values.at(4).get<double>() * radians, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(values.at(5).get<double>() * radians, Eigen::Vector3d::UnitX())).toRotationMatrix();
            const double position_error = (actual.translation() - position).norm();
            const double rotation_error = (actual.rotation() - rotation).norm();
            require(std::isfinite(position_error) && std::isfinite(rotation_error), "nonfinite MORA FK");
            maximum_position = std::max(maximum_position, position_error);
            maximum_rotation = std::max(maximum_rotation, rotation_error);
            comparisons.push_back({{"position_error_m", position_error}, {"rotation_matrix_error", rotation_error}});
        }
        require(comparisons.size() >= 13, "insufficient recorded controller FK poses");
        require(maximum_mapping < 1e-12, "prediction geometry requires identity command/model joint coordinates");
        require(maximum_position < 1e-6 && maximum_rotation < 1e-6, "MORA/controller FK mismatch");
        result.update({{"passed", true}, {"poses", comparisons}, {"dof", limits.dof},
                       {"maximum_position_error_m", maximum_position}, {"maximum_rotation_matrix_error", maximum_rotation},
                       {"maximum_mapping_error_rad", maximum_mapping}, {"joint_limits_match", true}});
        // Synthetic states below are ONLY for an in-process recorder. They
        // cannot serve as a hardware initial accepted-command snapshot.
        microi_mpc::MicroiMPC controller;
        const auto model_loaded = controller.loadRobotModel(argv[1]);
        if (!model_loaded) throw std::runtime_error(model_loaded.message);
        auto scaled = controller.model().jointLimit();
        for (std::size_t axis = 0; axis < scaled.dof; ++axis)
        {
            scaled.velocity_max[axis] *= .1;
            scaled.acceleration_max[axis] *= .1;
            scaled.jerk_max[axis] *= .1;
        }
        controller.model().setJointLimit(scaled);
        microi_mpc::MicroiMPCConfig config;
        config.control_period = config.mpc.dt = .016;
        config.mpc.horizon = 32;
        config.mpc.qp_backend = microi_mpc::mpc::QpBackend::kHpipm;
        config.mpc.weight_tracking = 20;
        config.mpc.weight_track_velocity = 2;
        config.mpc.weight_track_acceleration = .5;
        config.mpc.weight_track_jerk = 0;
        config.mpc.solver_eps_abs = config.mpc.solver_eps_rel = 1e-6;
        config.reference_strategy = microi_mpc::reference::ReferenceStrategy::kMir;
        config.mir.mode = microi_mpc::reference::MirTrackingMode::kDirect;
        config.cbf.enabled = false;
        const auto configured = controller.configure(config);
        if (!configured) throw std::runtime_error(configured.message);
        microi_mpc::JointPosition start{}, goal{};
        for (std::size_t axis = 0; axis < scaled.dof; ++axis) goal[axis] = axis % 2 ? -.01 : .01;
        controller.reset(start);
        const auto target = controller.updateTarget(goal);
        if (!target) throw std::runtime_error(target.message);
        microi_mpc::transport::RecordingTransport recorder;
        microi_mpc::RealtimeLoopConfig loop;
        loop.points_per_segment = 16;
        loop.period_s = .016;
        loop.sample_period_s = .001;
        loop.sleep = loop.use_feedback = false;
        loop.max_duration_s = 10;
        loop.settle_rad = 1e-4;
        loop.settle_velocity_rad_s = 2e-4;
        loop.settle_acceleration_rad_s2 = 1e-3;
        loop.settle_cycles = 5;
        microi_mpc::RealtimeLoop runner;
        const auto run = runner.run(controller, recorder, loop);
        if (!run) throw std::runtime_error("recording-only check: " + run.message);
        result["recording_check"] = {{"transport", "in_process_recording"},
            {"start_rad", std::vector<double>(start.begin(), start.begin() + 6)},
            {"goal_rad", std::vector<double>(goal.begin(), goal.begin() + 6)},
            {"speed_scale", .1}, {"horizon", 32}, {"horizon_s", .512},
            {"points_per_packet", 16}, {"sample_s", .001}, {"recorded_samples", recorder.sent.size()},
            {"steps", run.value.steps}, {"max_scaled_derivative_ratio", run.value.max_limit_ratio},
            {"settled", run.value.settled}, {"stops", recorder.stops},
            {"final_command_rad", std::vector<double>(run.value.final_command_rad.begin(), run.value.final_command_rad.begin() + 6)},
            {"collision_avoidance_checked", false}};
        require(run.value.settled && recorder.stops == 0 && run.value.max_limit_ratio <= 1 + 1e-8,
                "synthetic MIR/MPC recording did not settle within scaled limits");
        result["recording_check"]["passed"] = true;
        if (argc == 6)
        {
            microi_mpc::collision::SceneLoaderOptions options;
            options.load_flange_tools = false;
            auto scene = microi_mpc::collision::SceneLoader::load(argv[5], 0, options);
            if (!scene) throw std::runtime_error(scene.message);
            require(scene.value.robot->GetRobotName() == adapter.moraRobot()->GetRobotName(), "virtual scene robot differs");
            std::array<std::vector<mora::ObjectsBaseSharedPtr>, 7> objects;
            for (const auto& object : scene.value.robot->GetAllColObjectsSharedPtr())
            {
                const auto link = scene.value.robot->GetLinkIndexFromObject(object.get());
                require(link && *link < objects.size(), "unmapped collision link");
                objects[*link].push_back(object);
            }
            mora::CollisionConfig collision;
            collision.calculate_collision = collision.calculate_self_collision = true;
            Json pairs = Json::array();
            for (int a = 0; a < 7; ++a) for (int b = a + 1; b < 7; ++b)
            {
                std::size_t total = 0, enabled = 0;
                for (const auto& oa : objects[a]) for (const auto& ob : objects[b])
                    for (auto* ca : oa->GetCollisionObjects()) for (auto* cb : ob->GetCollisionObjects())
                    {
                        ++total;
                        enabled += mora::CanCollide(ca, cb, collision);
                    }
                require(total > 0 && (enabled == 0 || enabled == total), "mixed or missing collision responses");
                if (enabled) pairs.push_back({a, b});
            }
            result["virtual_scene"] = {{"self_link_pairs", pairs}, {"self_pair_count", pairs.size()},
                {"scene_config_sha256", sha256((std::string(argv[5]) + "/config.json").c_str())},
                {"static_pieces", scene.value.num_static_pieces}, {"robot_name", scene.value.robot->GetRobotName()},
                {"scope", "MORA response inventory; not physical geometry validation"}};
        }
    }
    catch (const std::exception& exception)
    {
        result["passed"] = false;
        result["error"] = exception.what();
    }
    std::ofstream output(argv[4]);
    output << result.dump(2) << '\n';
    std::cout << result.dump() << '\n';
    return result.at("passed").get<bool>() && output.good() ? 0 : 1;
}
