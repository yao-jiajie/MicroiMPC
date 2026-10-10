#include "microi_mpc/collision/scene_loader.h"

#include <mora/collision/collision_types.h>
#include <mora/math/rotation_utils.h>
#include <mora/xml_parser/primitives.h>
#include <mora/xml_parser/urdf_parser.h>

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

#include "microi_mpc/constants.h"
#include "microi_mpc/logger.h"

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace microi_mpc::collision
{
    namespace
    {

        constexpr int kDeviceDisabled = 1;

        bool isNumberedConvexPiece(const fs::path &path)
        {
            const auto ext = path.extension().string();
            if (ext != ".STL" && ext != ".stl")
            {
                return false;
            }
            const auto stem = path.stem().string();
            if (stem.size() < 4)
            {
                return false;
            }
            const std::string suffix = stem.substr(stem.size() - 4);
            return suffix[0] == '_' && std::isdigit(static_cast<unsigned char>(suffix[1])) &&
                   std::isdigit(static_cast<unsigned char>(suffix[2])) &&
                   std::isdigit(static_cast<unsigned char>(suffix[3]));
        }

        std::vector<fs::path> collectConvexPieces(const fs::path &device_dir)
        {
            std::vector<fs::path> pieces;
            const fs::path collision_dir = device_dir / "collision";
            if (!fs::is_directory(collision_dir))
            {
                return pieces;
            }
            for (const auto &entry : fs::directory_iterator(collision_dir))
            {
                if (entry.is_regular_file() && isNumberedConvexPiece(entry.path()))
                {
                    pieces.push_back(entry.path());
                }
            }
            std::sort(pieces.begin(), pieces.end());
            return pieces;
        }

        /// Collision pieces a planning-side loader uses: the <convex> entries
        /// declared in the device URDF, resolved against the URDF's directory.
        /// The directory scan above is NOT the primary source because some
        /// device directories ship more decomposed pieces than their URDF
        /// declares (the C12A 机台 declares 2 but ships 32).
        /// universalplanningandcollision loads only the declared ones; loading
        /// the rest lets the table hull wrap the arm base, which is exactly
        /// why that device used to need an exclusion. The single <convex_hull>
        /// (_cvx) file is not loaded; the arm, tools and these pieces all use
        /// the declared <convex> bodies.
        std::vector<fs::path> collectDeclaredConvexPieces(const fs::path &urdf_path)
        {
            std::vector<fs::path> pieces;
            if (urdf_path.empty() || !fs::is_regular_file(urdf_path))
            {
                return pieces;
            }
            mora::xml_parser::ModelInterfaceSharedPtr model;
            try
            {
                model = mora::xml_parser::ParseURDFFile(urdf_path.string());
            }
            catch (const std::exception &)
            {
                return pieces;
            }
            if (!model)
            {
                return pieces;
            }
            std::vector<mora::xml_parser::LinkSharedPtr> links;
            model->getLinks(links);
            const fs::path urdf_dir = urdf_path.parent_path();
            for (const auto &link : links)
            {
                for (const auto &collision : link->collision)
                {
                    for (const auto &primitive : collision->primitives)
                    {
                        if (primitive->type != mora::xml_parser::PrimitiveType::kConvex)
                        {
                            continue;
                        }
                        const auto *convex = dynamic_cast<const mora::xml_parser::Convex *>(primitive.get());
                        if (convex == nullptr || convex->filename.empty())
                        {
                            continue;
                        }
                        pieces.push_back(urdf_dir / fs::path(convex->filename));
                    }
                }
            }
            std::sort(pieces.begin(), pieces.end());
            return pieces;
        }

        std::string jsonString(const json &node, const char *key)
        {
            if (!node.is_object() || !node.contains(key) || !node[key].is_string())
            {
                return {};
            }
            return node[key].get<std::string>();
        }

        std::vector<double> jsonPose6(const json &node, const char *key)
        {
            if (!node.is_object() || !node.contains(key) || !node[key].is_array() || node[key].size() != 6)
            {
                return {};
            }
            std::vector<double> pose;
            pose.reserve(6);
            for (const auto &v : node[key])
            {
                if (!v.is_number())
                {
                    return {};
                }
                pose.push_back(v.get<double>());
            }
            return pose;
        }

        /// World pose of a static device. Only coord_design_transformation is
        /// used: universalplanningandcollision ignores coord_cali_transformation,
        /// and the two fields are equal whenever the device is calibrated, so
        /// composing them would apply the pose twice.
        mora::SE3 deviceWorldPose(const json &dev)
        {
            const json &params = dev.contains("parameters") ? dev["parameters"] : json::object();
            return SceneLoader::poseVectorToSe3(jsonPose6(params, "coord_design_transformation"));
        }

        /// "base_link" -> 0, "link<N>" -> N. Empty / unknown -> DOF (flange).
        int resolveMountLinkIndex(const std::string &link_name, size_t dof)
        {
            if (link_name.empty())
            {
                return static_cast<int>(dof);
            }
            if (link_name == "base_link" || link_name == "base")
            {
                return 0;
            }
            const auto digit = link_name.find_first_of("0123456789");
            if (digit == std::string::npos)
            {
                return static_cast<int>(dof);
            }
            const int index = std::atoi(link_name.c_str() + digit);
            if (index < 0 || static_cast<size_t>(index) > dof)
            {
                return static_cast<int>(dof);
            }
            return index;
        }

    }  // namespace

    mora::SE3 SceneLoader::poseVectorToSe3(const std::vector<double> &pose6)
    {
        mora::SE3 tf = mora::SE3::Identity();
        if (pose6.size() != 6)
        {
            return tf;
        }
        tf.translation() = mora::Vector3(pose6[0], pose6[1], pose6[2]);
        tf.linear() = mora::EulerAngleToRotation(mora::Vector3(pose6[3], pose6[4], pose6[5]), mora::EulerOrder::kSXYZ);
        return tf;
    }

    Result<Scene> SceneLoader::load(const std::string &scene_dir, unsigned robot_instance_id, const Options &options)
    {
        const fs::path root(scene_dir);
        const fs::path config_path = root / "config.json";
        if (!fs::is_regular_file(config_path))
        {
            return Result<Scene>::failure(ErrorCode::kInvalidArgument, "scene_dir missing config.json: " + scene_dir);
        }

        std::ifstream in(config_path);
        if (!in)
        {
            return Result<Scene>::failure(ErrorCode::kInvalidArgument, "cannot open config.json");
        }

        json config;
        try
        {
            in >> config;
        }
        catch (const std::exception &e)
        {
            return Result<Scene>::failure(ErrorCode::kInvalidArgument,
                                          std::string("config.json parse error: ") + e.what());
        }

        if (!config.contains("devices") || !config["devices"].is_object())
        {
            return Result<Scene>::failure(ErrorCode::kInvalidArgument, "config.json has no devices");
        }

        const auto &devices = config["devices"];
        if (!devices.contains("robot_arm") || !devices["robot_arm"].is_array() || devices["robot_arm"].empty())
        {
            return Result<Scene>::failure(ErrorCode::kInvalidArgument, "no robot_arm device in config.json");
        }
        const json &arm_devs = devices["robot_arm"];
        if (options.controlled_arm_index >= arm_devs.size())
        {
            return Result<Scene>::failure(ErrorCode::kInvalidArgument,
                                          "controlled_arm_index " + std::to_string(options.controlled_arm_index) +
                                              " out of range for " + std::to_string(arm_devs.size()) +
                                              " robot_arm entries");
        }

        struct ArmSpec
        {
            std::string id;
            fs::path urdf_path;
            /// World pose of the base. Applied with Robot::SetBaseTransform:
            /// MORA parses the URDF world joint but does not use its origin as
            /// the base pose, so the platform's coord_design_transformation is
            /// the placement that actually takes effect.
            mora::SE3 base_pose = mora::SE3::Identity();
        };
        std::vector<ArmSpec> arms;
        for (const auto &arm_dev : arm_devs)
        {
            const std::string id = jsonString(arm_dev, "id");
            if (id.empty())
            {
                return Result<Scene>::failure(ErrorCode::kInvalidArgument, "robot_arm device has no id");
            }
            if (std::any_of(arms.begin(), arms.end(), [&](const ArmSpec &arm) { return arm.id == id; }))
            {
                return Result<Scene>::failure(ErrorCode::kInvalidArgument, "duplicate robot_arm id: " + id);
            }
            const fs::path urdf = root / ("device_" + id) / "robot_link.urdf";
            if (!fs::is_regular_file(urdf))
            {
                return Result<Scene>::failure(ErrorCode::kModelError, "arm URDF not found: " + urdf.string());
            }
            // Base placement comes from coord_design_transformation, matching
            // the platform and MORA's own dual-arm example (the URDF world
            // joint origin is parsed but not applied). Identity keeps every
            // shipped scene exactly as before.
            arms.push_back({id, urdf, deviceWorldPose(arm_dev)});
            if (!arms.back().base_pose.isApprox(mora::SE3::Identity(), 1e-9))
            {
                MIM_LOG_INFO("robot_arm [%s] base placed by coord_design_transformation", id.c_str());
            }
        }
        const std::string arm_id = arms[options.controlled_arm_index].id;

        struct StaticDevice
        {
            std::string id;
            mora::SE3 tf_world_device;
            fs::path urdf_path;
        };
        struct ToolDevice
        {
            std::string id;
            mora::SE3 tf_mount_tool;
            std::string mount_link;
            fs::path urdf_path;
            std::size_t arm_index = 0;
        };

        std::vector<StaticDevice> static_devices;
        std::vector<ToolDevice> tool_devices;

        const auto device_urdf_path = [&](const json &dev, const std::string &id) -> fs::path
        {
            const json &file_property = dev.contains("file_property") ? dev["file_property"] : json::object();
            const std::string relative = jsonString(file_property, "path");
            if (relative.empty())
            {
                return {};
            }
            const std::string stripped = relative.front() == '/' ? relative.substr(1) : relative;
            return root / ("device_" + id) / stripped;
        };

        for (const auto &[category, entries] : devices.items())
        {
            if (category == "robot_arm" || category == "modbus" || !entries.is_array())
            {
                continue;
            }
            for (const auto &dev : entries)
            {
                const std::string id = jsonString(dev, "id");
                if (id.empty())
                {
                    continue;
                }
                if (dev.value("is_enabled", 0) == kDeviceDisabled)
                {
                    continue;
                }

                const json &mount = dev.contains("mount") ? dev["mount"] : json::object();
                const json &params = dev.contains("parameters") ? dev["parameters"] : json::object();
                const std::string parent = jsonString(mount, "parent_assembly_device_id");

                // Cameras are calibrated frames rather than physical hulls; the
                // reference loader places them without the tool2flange offset.
                const bool is_camera = jsonString(dev, "tool_type") == "camera";
                const mora::SE3 tool_pose =
                    is_camera ? mora::SE3::Identity() : poseVectorToSe3(jsonPose6(params, "tool2flange"));

                const auto parent_arm =
                    std::find_if(arms.begin(), arms.end(), [&](const ArmSpec &arm) { return arm.id == parent; });
                if (parent_arm == arms.end())
                {
                    // Unmounted devices are world obstacles. Obstacles carry
                    // coord_design_transformation; tools reuse tool2flange as
                    // their world pose, which is what the reference loader does.
                    const bool is_tool = params.contains("tool2flange");
                    static_devices.push_back(
                        {id, is_tool ? tool_pose : deviceWorldPose(dev), device_urdf_path(dev, id)});
                    continue;
                }

                // Mounted device: a flange tool. The URDF lives in the device
                // directory under file_property.path (leading '/' stripped).
                tool_devices.push_back({id, tool_pose, jsonString(mount, "parent_assembly_device_link"),
                                        device_urdf_path(dev, id),
                                        static_cast<std::size_t>(parent_arm - arms.begin())});
            }
        }

        const auto by_id = [](const auto &a, const auto &b) { return a.id < b.id; };
        std::sort(static_devices.begin(), static_devices.end(), by_id);
        std::sort(tool_devices.begin(), tool_devices.end(), by_id);

        Scene scene;
        scene.scene_dir = scene_dir;
        scene.config_path = config_path.lexically_normal().string();
        fs::path cell = root;
        if (cell.filename().empty())
        {
            cell = cell.parent_path();
        }
        scene.cell_id = cell.filename().string();
        scene.arm_device_id = arm_id;
        scene.controlled_arm_index = options.controlled_arm_index;
        for (const auto &arm : arms)
        {
            scene.arm_device_ids.push_back(arm.id);
        }

        try
        {
            scene.env = std::make_shared<mora::PlanEnvironment>();
            std::vector<unsigned> robot_ids;
            robot_ids.reserve(arms.size());
            for (size_t i = 0; i < arms.size(); ++i)
            {
                // MORA ids must be unique within one environment: index them
                // when the scene has several arms, keep robot_instance_id for
                // the single-arm clone case.
                const unsigned robot_id = (arms.size() == 1) ? robot_instance_id : static_cast<unsigned>(i);
                // kMixGroup: one convex body per URDF <convex> piece, the same
                // model MRMP uses. <convex_hull> (_cvx) is not read.
                auto robot = std::make_shared<mora::Robot>(arms[i].urdf_path.string(),
                                                           mora::CollisionModelType::kMixGroup, robot_id,
                                                           /*dump_urdf_to_local=*/false,
                                                           /*load_link_objects=*/true);
                robot->SetBaseTransform(arms[i].base_pose);
                if (!scene.env->AddRobot(robot))
                {
                    return Result<Scene>::failure(ErrorCode::kModelError, "PlanEnvironment::AddRobot failed");
                }
                robot_ids.push_back(robot_id);
                scene.robots.push_back(std::move(robot));
            }
            scene.robot = scene.robots[options.controlled_arm_index];
            scene.drives_all_arms = options.drive_all_arms && scene.robots.size() > 1u;
            // Keep every non-controlled arm in the environment but deactivated:
            // its links become environment geometry (kOtherRobot), so the CBF
            // pairs the controlled arm with the real other arm instead of a
            // coarse box approximation, and arm-arm contact needs no Jacobian
            // from the other side.
            // Non-controlled arms are deactivated in every mode: MORA then
            // treats their links as kOtherRobot, and the collision channel
            // reports arm-arm contacts with signed distances. Drive-all mode
            // differs only in that CollisionQuery drives them too and builds
            // one gradient block per arm, so the one QP sees both Jacobians.
            for (size_t i = 0; i < scene.robots.size(); ++i)
            {
                if (i == options.controlled_arm_index)
                {
                    continue;
                }
                if (!scene.env->DeactivateRobot(robot_ids[i]))
                {
                    return Result<Scene>::failure(ErrorCode::kModelError, "PlanEnvironment::DeactivateRobot failed");
                }
            }
            if (!scene.env->SetMasterRobot(robot_ids[options.controlled_arm_index]))
            {
                return Result<Scene>::failure(ErrorCode::kModelError, "PlanEnvironment::SetMasterRobot failed");
            }

            std::vector<bool> exclusion_used(options.excluded_static_pieces.size(), false);
            for (const auto &device : static_devices)
            {
                const int pieces_before = scene.num_static_pieces;
                const bool is_dynamic = std::find(options.dynamic_device_ids.begin(), options.dynamic_device_ids.end(),
                                                  device.id) != options.dynamic_device_ids.end();
                // Dynamic devices load as one ObjectGroup: a runtime frame
                // then moves the whole device with a single SetTransform while
                // the pair keys keep their "obs/<id>/<piece>" names.
                std::shared_ptr<mora::ObjectGroup> dynamic_group;
                if (is_dynamic)
                {
                    dynamic_group = std::make_shared<mora::ObjectGroup>();
                    dynamic_group->SetName("obs/" + device.id);
                }
                // Match planning: collision geometry is the multiple convex
                // pieces the device URDF declares, not every numbered STL in
                // the directory and not the single _cvx hull.
                std::vector<fs::path> pieces = collectDeclaredConvexPieces(device.urdf_path);
                if (pieces.empty())
                {
                    // URDF missing or declares no <convex> pieces: keep the old
                    // directory scan so such devices still load.
                    pieces = collectConvexPieces(root / ("device_" + device.id));
                }
                else
                {
                    // Consistency diagnostic: files on disk beyond the URDF
                    // declaration would silently change the scene if anyone
                    // reverted to directory scanning (the C12A 机台 ships 30
                    // undeclared pieces that wrap the arm base). Say so.
                    const std::vector<fs::path> on_disk = collectConvexPieces(root / ("device_" + device.id));
                    if (on_disk.size() > pieces.size())
                    {
                        MIM_LOG_WARN(
                            "device [%s] ships %zu convex pieces but its URDF declares %zu; loading "
                            "only the declared ones, matching universalplanningandcollision",
                            device.id.c_str(), on_disk.size(), pieces.size());
                    }
                }
                for (const auto &piece : pieces)
                {
                    const std::string suffix = device.id + "/" + piece.stem().string();
                    const std::string name = "obs/" + suffix;

                    bool excluded = false;
                    for (size_t e = 0; e < options.excluded_static_pieces.size(); ++e)
                    {
                        const std::string &pattern = options.excluded_static_pieces[e];
                        if (pattern == name || pattern == suffix || pattern == device.id ||
                            pattern == "obs/" + device.id)
                        {
                            exclusion_used[e] = true;
                            excluded = true;
                        }
                    }
                    if (excluded)
                    {
                        scene.excluded_pieces.push_back(name);
                        continue;
                    }

                    auto obj = std::make_shared<mora::MeshObject>(piece.string(), device.tf_world_device,
                                                                  /*is_convex=*/true,
                                                                  /*dump_stl_to_local=*/0u);
                    obj->SetCollisionObjectType(mora::CollisionObjectType::kEnv);
                    if (is_dynamic)
                    {
                        // The group renames children to
                        // "obs/<device_id>/<piece>" from the short stem.
                        obj->SetName(piece.stem().string());
                        if (!dynamic_group->AddObject(obj, mora::SE3::Identity(), /*rename=*/true))
                        {
                            return Result<Scene>::failure(ErrorCode::kModelError, "ObjectGroup rejected piece " + name);
                        }
                    }
                    else
                    {
                        obj->SetName(name);
                        if (!scene.env->AddObject(obj))
                        {
                            // A declared piece that cannot be registered means the
                            // scene and the loader disagree; failing loud is better
                            // than planning against silently missing geometry.
                            return Result<Scene>::failure(ErrorCode::kModelError,
                                                          "PlanEnvironment rejected static piece " + name);
                        }
                    }
                    ++scene.num_static_pieces;
                }
                if (is_dynamic)
                {
                    // The group's identity transform reproduces the pieces'
                    // device-frame placement; a runtime frame sets the group
                    // transform, which moves every piece with it.
                    dynamic_group->SetTransform(mora::SE3::Identity());
                    if (!scene.env->AddObject(dynamic_group))
                    {
                        return Result<Scene>::failure(ErrorCode::kModelError,
                                                      "PlanEnvironment rejected dynamic device " + device.id);
                    }
                    scene.dynamic_device_ids.push_back(device.id);
                    scene.dynamic_devices[device.id] = dynamic_group;
                }
                else if (scene.num_static_pieces > pieces_before)
                {
                    ++scene.num_static_devices;
                    scene.static_device_ids.push_back(device.id);
                }
            }

            for (size_t e = 0; e < exclusion_used.size(); ++e)
            {
                if (!exclusion_used[e])
                {
                    return Result<Scene>::failure(
                        ErrorCode::kInvalidArgument,
                        "excluded_static_pieces entry matches no piece: " + options.excluded_static_pieces[e]);
                }
            }

            if (!options.load_flange_tools)
            {
                tool_devices.clear();
            }
            for (const auto &device : tool_devices)
            {
                // Same mechanism as universalplanningandcollision: load the
                // tool URDF as an ObjectGroup, wrap it in a mora::Mountable
                // with tool2flange as the mount-relative transform, and hand
                // it to its arm's robot. From then on MORA moves the tool with
                // that arm (FK, collision and visualization), which is what a
                // CBF query and the viewer both want.
                try
                {
                    // kMixGroup: each <convex> piece becomes its own convex
                    // collision object, the same representation the planning
                    // side mounts (the _cvx single hull is not used).
                    auto group =
                        mora::ObjectGroup::CreateFromURDF(device.urdf_path, mora::CollisionModelType::kMixGroup, false);
                    const std::string tool_name = "tool/" + device.id;
                    group->SetName(tool_name);
                    // Children may keep default names (no '/' to rewrite);
                    // give every piece a unique tool-prefixed name so contact
                    // reports are unambiguous.
                    for (const auto &child : group->GetAllObjects())
                    {
                        child->SetName(tool_name + "/" + child->GetName());
                    }

                    auto mountable = std::make_shared<mora::Mountable>(group, device.tf_mount_tool);
                    mountable->SetName(tool_name);
                    auto &target_robot = *scene.robots[device.arm_index];
                    if (!target_robot.SetMountable(mountable, device.mount_link))
                    {
                        MIM_LOG_WARN("[%s] could not be mounted on link [%s]; tool is not loaded.", tool_name.c_str(),
                                     device.mount_link.c_str());
                        continue;
                    }

                    // In the default single-arm mode only the controlled arm's
                    // tools are CBF row sources; the other arms' tools stay
                    // environment geometry attached to their (deactivated)
                    // robot. Drive-all mode tracks every arm's tools because both
                    // arms' joints are decision variables.
                    FlangeTool tool;
                    tool.object = group;
                    tool.tf_mount_tool = device.tf_mount_tool;
                    tool.mount_link_index = resolveMountLinkIndex(device.mount_link, target_robot.GetDOF());
                    tool.arm_index = device.arm_index;
                    tool.device_id = device.id;
                    if (!scene.drives_all_arms && device.arm_index != scene.controlled_arm_index)
                    {
                        scene.external_flange_tools.push_back(std::move(tool));
                        continue;
                    }
                    scene.flange_tool_ids.push_back(device.id);
                    scene.flange_tools.push_back(std::move(tool));
                }
                catch (const std::exception &e)
                {
                    // A broken tool URDF must not kill the whole scene: the
                    // arm and obstacles still load, just without this tool.
                    // Say so instead of failing silently.
                    MIM_LOG_WARN("flange tool [%s] skipped: %s", device.urdf_path.string().c_str(), e.what());
                    continue;
                }
            }
        }
        catch (const std::exception &e)
        {
            return Result<Scene>::failure(ErrorCode::kModelError, std::string("SceneLoader::load failed: ") + e.what());
        }

        if (scene.num_static_pieces == 0)
        {
            // A robot-only scene (e.g. the dual-arm demo without a table) has
            // no environment geometry, but the arms themselves are collision
            // geometry. The old hard failure was there to catch broken cells;
            // keep a warning so a misconfigured cell is still visible.
            MIM_LOG_WARN("scene [%s] has no static convex pieces; only the robot(s) are collision geometry",
                         scene_dir.c_str());
        }

        return Result<Scene>::success(std::move(scene));
    }

    Result<SceneManifest> SceneLoader::inspect(const std::string &scene_dir)
    {
        const fs::path root(scene_dir);
        const fs::path config_path = root / "config.json";
        if (!fs::is_regular_file(config_path))
        {
            return Result<SceneManifest>::failure(ErrorCode::kInvalidArgument,
                                                  "scene_dir missing config.json: " + scene_dir);
        }

        std::ifstream in(config_path);
        if (!in)
        {
            return Result<SceneManifest>::failure(ErrorCode::kInvalidArgument, "cannot open config.json");
        }

        json config;
        try
        {
            in >> config;
        }
        catch (const std::exception &e)
        {
            return Result<SceneManifest>::failure(ErrorCode::kInvalidArgument,
                                                  std::string("config.json parse error: ") + e.what());
        }

        if (!config.contains("devices") || !config["devices"].is_object())
        {
            return Result<SceneManifest>::failure(ErrorCode::kInvalidArgument, "config.json has no devices");
        }

        const auto &devices = config["devices"];
        if (!devices.contains("robot_arm") || !devices["robot_arm"].is_array() || devices["robot_arm"].empty())
        {
            return Result<SceneManifest>::failure(ErrorCode::kInvalidArgument, "no robot_arm device in config.json");
        }
        const json &arm_dev = devices["robot_arm"][0];
        const std::string arm_id = jsonString(arm_dev, "id");
        if (arm_id.empty())
        {
            return Result<SceneManifest>::failure(ErrorCode::kInvalidArgument, "robot_arm device has no id");
        }

        SceneManifest out;
        out.scene_dir = scene_dir;
        out.config_path = config_path.lexically_normal().string();
        fs::path cell = root;
        if (cell.filename().empty())
        {
            cell = cell.parent_path();
        }
        out.cell_id = cell.filename().string();
        out.arm_device_id = arm_id;
        out.arm_urdf = (root / ("device_" + arm_id) / "robot_link.urdf").lexically_normal().string();
        for (const auto &entry : devices["robot_arm"])
        {
            const std::string id = jsonString(entry, "id");
            if (id.empty())
            {
                continue;
            }
            out.arm_device_ids.push_back(id);
            out.devices.push_back({id, "robot_arm", "arm"});
        }

        for (const auto &[category, entries] : devices.items())
        {
            if (category == "robot_arm" || category == "modbus" || !entries.is_array())
            {
                continue;
            }
            for (const auto &dev : entries)
            {
                const std::string id = jsonString(dev, "id");
                if (id.empty())
                {
                    continue;
                }
                SceneDevice row;
                row.id = id;
                row.category = category;
                if (dev.value("is_enabled", 0) == kDeviceDisabled)
                {
                    row.role = "disabled";
                    out.devices.push_back(std::move(row));
                    continue;
                }
                const json &mount = dev.contains("mount") ? dev["mount"] : json::object();
                const std::string parent = jsonString(mount, "parent_assembly_device_id");
                row.role = (parent == arm_id) ? "flange_tool" : "static";
                out.devices.push_back(std::move(row));
            }
        }

        return Result<SceneManifest>::success(std::move(out));
    }

    std::string SceneLoader::sceneDirForCell(const std::string &assets_root, const std::string &cell_id)
    {
        return (fs::path(assets_root) / cell_id).lexically_normal().string();
    }

    namespace
    {
        /// Resolve a path from a site JSON against that file's directory:
        /// absolute paths pass through untouched, relative paths are rooted at
        /// the directory containing the file. The committed config/scene.json
        /// therefore ships with "assets_root": "../assets" and resolves to the
        /// repo's own scene assets (config/ -> repo root -> assets/).
        fs::path resolveSitePath(const fs::path &path, const fs::path &site_file_dir)
        {
            if (path.empty() || path.is_absolute())
            {
                return path;
            }
            return (site_file_dir / path).lexically_normal();
        }

        void applySiteJson(const json &node, const fs::path &file_dir, SceneSiteConfig *out)
        {
            if (!node.is_object() || out == nullptr)
            {
                return;
            }
            if (node.contains("assets_root") && node["assets_root"].is_string())
            {
                out->assets_root = resolveSitePath(fs::path(node["assets_root"].get<std::string>()), file_dir).string();
            }
            if (node.contains("cell_id") && node["cell_id"].is_string())
            {
                const std::string id = node["cell_id"].get<std::string>();
                if (!id.empty())
                {
                    out->cell_id = id;
                }
            }
            if (node.contains("excluded_devices") && node["excluded_devices"].is_array())
            {
                out->excluded_devices.clear();
                for (const auto &item : node["excluded_devices"])
                {
                    if (item.is_string())
                    {
                        const std::string id = item.get<std::string>();
                        if (!id.empty())
                        {
                            out->excluded_devices.push_back(id);
                        }
                    }
                }
            }
        }

        bool readSiteJson(const fs::path &path, SceneSiteConfig *out)
        {
            if (!fs::is_regular_file(path))
            {
                return false;
            }
            std::ifstream in(path);
            if (!in)
            {
                return false;
            }
            json node;
            try
            {
                in >> node;
            }
            catch (const std::exception &)
            {
                return false;
            }
            applySiteJson(node, path.parent_path(), out);
            out->path = path.lexically_normal().string();
            return true;
        }

        std::vector<fs::path> siteSearchRoots()
        {
            std::vector<fs::path> roots;
            const auto push = [&](fs::path p)
            {
                if (p.empty())
                {
                    return;
                }
                std::error_code ec;
                p = fs::absolute(p, ec);
                if (ec)
                {
                    return;
                }
                p = p.lexically_normal();
                for (const auto &existing : roots)
                {
                    if (existing == p)
                    {
                        return;
                    }
                }
                roots.push_back(std::move(p));
            };

            std::error_code ec;
            fs::path here = fs::current_path(ec);
            for (int i = 0; i < 8 && !ec && !here.empty(); ++i)
            {
                push(here);
                const fs::path parent = here.parent_path();
                if (parent == here)
                {
                    break;
                }
                here = parent;
            }
            return roots;
        }
    }  // namespace

    SceneSiteConfig SceneLoader::loadSiteConfig()
    {
        SceneSiteConfig out;
        out.cell_id = constants::kDefaultC12aCellId;
        out.excluded_devices = {};

        for (const auto &root : siteSearchRoots())
        {
            const fs::path shared = root / constants::kSceneConfigRelPath;
            const fs::path local = root / constants::kSceneLocalConfigRelPath;
            const bool have_shared = fs::is_regular_file(shared);
            const bool have_local = fs::is_regular_file(local);
            if (!have_shared && !have_local)
            {
                continue;
            }
            if (have_shared)
            {
                readSiteJson(shared, &out);
            }
            if (have_local)
            {
                readSiteJson(local, &out);
            }
            break;
        }
        return out;
    }

    std::vector<std::string> SceneLoader::defaultExcludedDevices() { return loadSiteConfig().excluded_devices; }

    std::string SceneLoader::resolveSceneDir(const std::string &scene_dir, const std::string &assets_root,
                                             const std::string &cell_id)
    {
        if (!scene_dir.empty())
        {
            return fs::path(scene_dir).lexically_normal().string();
        }
        const SceneSiteConfig site = loadSiteConfig();
        std::string root = assets_root;
        if (root.empty())
        {
            root = site.assets_root;
        }
        if (root.empty())
        {
            return {};
        }
        const std::string id =
            !cell_id.empty() ? cell_id : (!site.cell_id.empty() ? site.cell_id : constants::kDefaultC12aCellId);
        return sceneDirForCell(root, id);
    }

    Result<Scene> SceneLoader::clone(const std::string &scene_dir, unsigned robot_instance_id, const Options &options)
    {
        return load(scene_dir, robot_instance_id, options);
    }

}  // namespace microi_mpc::collision
