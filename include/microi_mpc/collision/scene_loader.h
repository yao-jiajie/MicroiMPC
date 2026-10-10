/*
 * microi_mpc - Load a planning_and_env scene into a MORA PlanEnvironment
 *
 * Scene layout (see planning_and_env_ros2 assets):
 *   <scene_dir>/config.json
 *   <scene_dir>/device_<id>/robot_link.urdf          (arm)
 *   <scene_dir>/device_<id>/collision/NAME_NNN.STL   (convex pieces)
 *   <scene_dir>/device_<id>/collision/NAME_cvx.STL   (single hull; not loaded)
 *
 * Device classification follows config.json devices.{robot_arm,obstacles,tools}:
 *   - mount.parent_assembly_device_id == arm id  -> flange tool, rides a link
 *   - otherwise                                  -> static obstacle in world
 *
 * Poses come from config.json and are never assumed to be identity:
 *   - static obstacle: parameters.coord_design_transformation
 *   - flange tool:     parameters.tool2flange, relative to the mount link
 * coord_cali_transformation is deliberately ignored, matching
 * universalplanningandcollision: when a device is calibrated the two fields hold
 * the same pose, so composing them would apply it twice. The arm's own pose
 * comes from its URDF world joint, not from config.json.
 *
 * All six-vectors are [x, y, z, roll, pitch, yaw] with fixed-axis X->Y->Z
 * (mora::EulerOrder::kSXYZ), matching universalplanningandcollision.
 */

#pragma once

#include <mora/env_objects/object_group.h>
#include <mora/planner/plan_environment.h>
#include <mora/robot/mountable.h>
#include <mora/robot/robot.h>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "microi_mpc/error.h"

namespace microi_mpc::collision
{

    /// Tooling mounted on the robot (mora::Mountable on a link), the same
    /// mechanism universalplanningandcollision uses: the tool URDF becomes an
    /// ObjectGroup, world pose is FK(mount_link) * tf_mount_tool, and MORA
    /// keeps it attached -- FK, collision and visualization all follow.
    struct FlangeTool
    {
        std::shared_ptr<mora::ObjectGroup> object;
        /// tool2flange from config.json, expressed in the mount link frame.
        mora::SE3 tf_mount_tool = mora::SE3::Identity();
        /// MORA link index the tool rides (0 = base, DOF = flange), within
        /// its own arm.
        int mount_link_index = -1;
        /// Which arm of Scene::robots owns this tool.
        std::size_t arm_index = 0;
        std::string device_id;
    };

    /// One device row from config.json (inspect / Scene summary).
    struct SceneDevice
    {
        std::string id;
        /// config.json key: robot_arm, obstacles, tools, ...
        std::string category;
        /// arm | static | flange_tool | disabled
        std::string role;
    };

    /// JSON-only view of a cell. Does not construct MORA meshes.
    struct SceneManifest
    {
        std::string scene_dir;
        std::string config_path;
        /// Directory basename, e.g. machine_2042522135246671872.
        std::string cell_id;
        /// First robot_arm entry (compat); see arm_device_ids.
        std::string arm_device_id;
        /// Every robot_arm entry, config order.
        std::vector<std::string> arm_device_ids;
        std::string arm_urdf;
        std::vector<SceneDevice> devices;
    };

    /// Parsed CNC / machine scene ready for CollisionQuery.
    struct Scene
    {
        std::string scene_dir;
        std::string config_path;
        std::string cell_id;
        /// Controlled arm's device id (compat; equals
        /// arm_device_ids[controlled_arm_index]).
        std::string arm_device_id;
        /// Every `devices.robot_arm` entry, config order.
        std::vector<std::string> arm_device_ids;
        /// Which arm this Scene controls. The other arms live in the same
        /// environment but are deactivated, so MORA treats their links as
        /// environment geometry and the collision query reports arm-arm
        /// contacts against the controlled arm. In unified mode every arm
        /// stays active and the query drives them as one system.
        std::size_t controlled_arm_index = 0;
        /// True when SceneLoaderOptions::drive_all_arms loaded every robot
        /// active: CollisionQuery then builds one gradient block per arm.
        bool drives_all_arms = false;
        std::vector<std::string> static_device_ids;
        /// Devices loaded as one movable ObjectGroup each (dynamic
        /// obstacles: fixed shapes, world pose updated per frame).
        std::vector<std::string> dynamic_device_ids;
        /// device id -> its group; SetTransform moves the whole device.
        std::map<std::string, std::shared_ptr<mora::ObjectGroup>> dynamic_devices;
        std::vector<std::string> flange_tool_ids;
        /// The controlled/active robot (robots[controlled_arm_index]).
        std::shared_ptr<mora::Robot> robot;
        /// All arm robots, index-aligned with arm_device_ids.
        std::vector<std::shared_ptr<mora::Robot>> robots;
        /// shared_ptr because MORA's own APIs (visualization, planners) take
        /// PlanEnvironmentSharedPtr; ownership still stays with the Scene.
        std::shared_ptr<mora::PlanEnvironment> env;
        /// Flange-mounted tooling of the controlled arm: mora::Mountable
        /// objects on the robot, so their transforms ride the arm inside MORA
        /// (FK / collision / viz). Tools on other arms are mounted on those
        /// robots but stay environment geometry here.
        std::vector<FlangeTool> flange_tools;
        /// Non-controlled mountables: geometry stays owned by MORA; metadata
        /// supplies the mount-link Jacobian for external witness velocity.
        std::vector<FlangeTool> external_flange_tools;
        int num_static_pieces = 0;
        /// Static devices that contributed at least one piece; a device whose
        /// pieces are all excluded is not counted.
        int num_static_devices = 0;
        /// Names of pieces dropped via Options::excluded_static_pieces.
        std::vector<std::string> excluded_pieces;
    };

    /// Machine / deploy paths. The committed `config/scene.json` ships with a
    /// relative `assets_root` ("../assets") that resolves against the repo, so
    /// a fresh checkout loads the in-tree scene without any local file. Machine
    /// paths (or a different cell) go in `config/scene.local.json` or the
    /// environment; relative paths there resolve against that file's directory.
    struct SceneSiteConfig
    {
        std::string path;
        std::string assets_root;
        std::string cell_id;
        std::vector<std::string> excluded_devices;
    };

    /// What to leave out when loading. At namespace scope because a nested class
    /// with default member initializers cannot be used as a `= {}` default
    /// argument of its own enclosing class (GCC parses the initializers last).
    struct SceneLoaderOptions
    {
        /// Static convex pieces to leave out of the environment. An entry
        /// naming one piece ("obs/<device_id>/<piece>" or the
        /// "<device_id>/<piece>" suffix) drops that piece; an entry naming a
        /// device ("obs/<device_id>" or bare "<device_id>") drops all of its
        /// pieces. Loading fails if an entry matches nothing, so a typo
        /// cannot silently keep an obstacle.
        ///
        /// Intended for geometry that is structurally in contact with the
        /// arm (mounting bosses, and frame parts that a miscalibrated cell
        /// places inside a link) and can therefore never satisfy a CBF.
        std::vector<std::string> excluded_static_pieces;

        /// Load the tooling bolted to the flange. Set to false to study the
        /// bare arm: the tools are the widest part of the kinematic chain, so
        /// dropping them changes which pairs the CBF sees.
        bool load_flange_tools = true;

        /// Devices whose world pose changes at runtime (dynamic
        /// obstacles). Their pieces are wrapped in one ObjectGroup per device
        /// so a frame applies one SetTransform; the pair keys keep their
        /// "obs/<device_id>/<piece>" names. Shapes and piece counts stay
        /// fixed; adding/removing pieces is a later version.
        std::vector<std::string> dynamic_device_ids;

        /// Drive every `robot_arm` from this one instance as a single system
        /// (the 12-axis dual-arm demo). Default false: only controlled_arm_index
        /// is driven, the others are environment geometry.
        bool drive_all_arms = false;

        /// Which `devices.robot_arm` entry this load controls. The other arms
        /// load into the same environment but are deactivated: MORA then
        /// treats their links as environment geometry, so the collision query
        /// reports arm-arm contacts while the Jacobian still comes from the
        /// controlled arm. Use one MicroiMPC per arm and refresh the other
        /// arm's joints per window (CollisionQuery::setExternalRobotJoints).
        std::size_t controlled_arm_index = 0;
    };

    /// Load / clone a scene directory into MORA.
    class SceneLoader
    {
       public:
        using Options = SceneLoaderOptions;

        /// Read config.json only: paths, cell / arm / device ids. No meshes.
        [[nodiscard]] static Result<SceneManifest> inspect(const std::string &scene_dir);

        /// `<assets_root>/<cell_id>`, lexically normalized.
        [[nodiscard]] static std::string sceneDirForCell(const std::string &assets_root, const std::string &cell_id);

        /// Site file: the nearest `config/scene.json` walking up from the
        /// current directory, overlaid by `config/scene.local.json`.
        [[nodiscard]] static SceneSiteConfig loadSiteConfig();

        /// Exclude list from the site file. Empty by default: the C12A 机台
        /// used to be excluded because the directory glob picked up 30
        /// undeclared pieces that wrap the arm base; the loader now reads the
        /// URDF-declared pieces only, so the mount loads like planning does.
        [[nodiscard]] static std::vector<std::string> defaultExcludedDevices();

        /// Pick a cell directory. `scene_dir` wins if set, else
        /// `<assets_root>/<cell_id>` (`assets_root` from the argument or the
        /// site file). Empty if nothing was provided. Does not load meshes.
        [[nodiscard]] static std::string resolveSceneDir(const std::string &scene_dir = {},
                                                         const std::string &assets_root = {},
                                                         const std::string &cell_id = {});

        /// Parse config.json, register static convex pieces, create flange tools.
        /// Devices with is_enabled == 1 are skipped, as in the reference loader.
        /// @param robot_instance_id passed to mora::Robot (distinct ids for clones).
        [[nodiscard]] static Result<Scene> load(const std::string &scene_dir, unsigned robot_instance_id = 0u,
                                                const Options &options = Options());

        /// Independent copy for a planner worker thread (MORA is not thread-safe).
        [[nodiscard]] static Result<Scene> clone(const std::string &scene_dir, unsigned robot_instance_id,
                                                 const Options &options = Options());

        /// [x, y, z, roll, pitch, yaw] -> SE3, fixed-axis X->Y->Z.
        [[nodiscard]] static mora::SE3 poseVectorToSe3(const std::vector<double> &pose6);
    };

}  // namespace microi_mpc::collision
