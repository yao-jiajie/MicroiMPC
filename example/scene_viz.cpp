/*
 * microi_mpc - Offline scene / trajectory viewer (debug only)
 *
 * Renders exactly the mora::PlanEnvironment that SceneLoader assembles, so the
 * geometry on screen is the geometry the CBF rows are computed from. Useful for
 * catching mount-offset and frame mistakes that a distance query happily
 * reports numbers for.
 *
 * Never link this into the RT path: the OSG viewer owns the calling thread
 * until the window closes.
 *
 * Requires a MORA built with -DINCLUDE_OSG=ON.
 *
 *   scene_viz <scene_dir> --pose 0,-0.4,0.8,0,0.6,0    # single pose + witnesses
 *   scene_viz <scene_dir> --path waypoints.csv         # animate a joint path
 *   scene_viz <scene_dir> --path a.csv --path b.csv    # two runs, Up/Down switches
 *   scene_viz <scene_dir> --teach                      # MORA teaching pendant
 */

#include <mora/tools/osg_helper/osg_helper.h>

#if defined(MORA_HAS_OSG)
#include <mora/tools/osg_helper/osg_event_handler.h>
#include <mora/tools/osg_helper/osg_utils.h>
#include <mora/tools/osg_helper/path_visualizer.h>

#include <osg/Depth>
#include <osg/Geode>
#include <osg/Geometry>
#include <osg/Group>
#include <osg/LineWidth>
#include <osg/Point>
#include <osgGA/TrackballManipulator>
#include <osgText/Text>
#include <osgViewer/Viewer>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "microi_mpc/collision/collision_query.h"
#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"
#include "microi_mpc/robot_model/jbt_c12a_limits.h"

using microi_mpc::JointPosition;
using microi_mpc::collision::CollisionQuery;
using microi_mpc::collision::ContactRow;
using microi_mpc::collision::SceneLoader;

namespace
{

    constexpr size_t kAxes = microi_mpc::robot_model::kC12aAxes;
    /// Dense 4 ms traces (line / slow_ref / fast) are shown below 10 Hz.
    /// Coarse SQP knots are already ~20 Hz and stay intact.
    constexpr double kDenseVizMaxHz = 10.0;
    constexpr size_t kPathDecimateMinPoints = 80;
    constexpr double kDynamicFramePeriodS = 0.05;
    constexpr double kDynamicShuttlePeriodS = 8.0;
    constexpr double kDynamicDurationS = 16.0;
    const mora::Vector3 kDynamicBoxSide{0.12, 0.12, 0.12};
    constexpr double kDynamicSphereRadius = 0.15;

    struct DynamicTrajectory
    {
        std::string object_name;
        mora::Vector3 start;
        mora::Vector3 goal;
    };

    const std::array<DynamicTrajectory, 4> kDynamicTrajectories{{
        {"dyn/dyn_obstacle_1", {0.901, 0.30, 0.803}, {1.30, -0.15, 0.03}},
        {"dyn/dyn_obstacle_2", {0.901, 0.52, 0.803}, {1.30, 0.07, 0.03}},
        {"dyn/dyn_obstacle_3", {0.901, 0.08, 0.803}, {1.30, -0.37, 0.03}},
        {"dyn/dyn_obstacle_4", {0.901, 0.30, 1.023}, {1.30, -0.15, 0.25}},
    }};

    struct RecordedDynamicFrame
    {
        std::uint64_t sequence = 0;
        double source_time_s = 0.0;
        decltype(mora::PathVisualizationSample::object_poses) poses;
    };

    std::vector<std::string> splitCsv(const std::string& csv);

    size_t denseVizStride()
    {
        const double dt = microi_mpc::constants::kDefaultControlPeriodSeconds;
        const double period = 1.0 / kDenseVizMaxHz;
        return static_cast<size_t>(std::floor(period / dt) + 1.0);
    }

    void usage(const char* argv0)
    {
        std::fprintf(stderr,
                     "usage: %s <scene_dir> [--pose j1,..,j6] [--path file.csv]\n"
                     "                      [--track ID:file.csv]... [--teach] [--dump FILE.csv]\n"
                     "                      [--activation METERS] [--safe METERS]\n"
                     "                      [--exclude piece[,piece...]] [--no-tools]\n"
                     "                      [--no-info] [--no-collision] [--no-decimate]\n"
                     "                      [--trace-overlay]\n"
                     "                      [--play] [--sample-period SECONDS]... [--speed FACTOR]\n"
                     "                      [--targets GOALS.csv]\n"
                     "                      [--dynamic FILE.csv]\n"
                     "                      [--dynamic-shape box|sphere]\n"
                     "                      [--window W,H] [--seek N]\n"
                     "  --pose     show one configuration plus its CBF witness points\n"
                     "  --dynamic  replay a dynamic-obstacle frame stream (seq,time_s,\n"
                     "             object_name,16 matrix values per line; needs a MORA build\n"
                     "             with PathVisualizationTrack). Left/Right steps samples.\n"
                     "  --dynamic-shape  build a 16 s / 20 Hz indexed track with four synthetic\n"
                     "             boxes or spheres; Left/Right steps synchronized samples.\n"
                     "             Combine with --dynamic to replay recorded poses for it.\n"
                     "  --dynamic-size  obstacle dimensions [m]: one value (sphere radius or\n"
                     "             cube side) or x,y,z box sides. Must match the size the\n"
                     "             producer gave MicroiMPC, or the picture lies.\n"
                     "  --path     animate a joint path; one comma-separated waypoint per line.\n"
                     "             Repeat to load several runs as switchable path segments;\n"
                     "             the HUD shows each waypoint's CBF margin h = d − d_safe.\n"
                     "  --track    ID:file.csv, repeatable. All --track paths form ONE indexed\n"
                     "             track and every robot moves to the same column together\n"
                     "             (multi-arm scenes; MORA robot ids are the robot_arm order).\n"
                     "             Paths must have the same length. HUD margins come from the\n"
                     "             controlled arm. Combine with --dynamic to step balls/obstacles\n"
                     "             on the same Left/Right index.\n"
                     "  --partner  ID:j1,..,jN, repeatable. Park one non-controlled robot at\n"
                     "             fixed joints for the whole replay (--pose / --path / --dynamic),\n"
                     "             e.g. a second arm left inside the controlled arm's workspace.\n"
                     "  --safe     env air gap [m]. Collision highlight and HUD use the same\n"
                     "             CBF margin h = d − d_safe (self is always 1 mm). h < 0 is a hit.\n"
                     "  --no-decimate  keep every --path sample (caller already chose the rate).\n"
                     "  --trace-overlay  draw the selected static --path TCP line through objects\n"
                     "             (display only; does not change collision checks).\n"
                     "  --play     play the selected complete static path to its end automatically;\n"
                     "             Space pauses/resumes, R restarts, Left/Right pauses and steps.\n"
                     "  --sample-period  CSV sample interval [s], default 0.004. One for all paths\n"
                     "             or one per --path. --speed is a positive playback factor.\n"
                     "  --targets  draw numbered target positions from joint-angle CSV; these\n"
                     "             markers do not add selectable playback paths.\n"
                     "  --window   viewer window size in pixels, W,H.\n"
                     "  --seek     open an indexed track at sample N instead of 0\n"
                     "             (offline frame capture; Left/Right still step).\n"
                     "  --teach    MORA RobotTeachingPendant on this cell. Jog, Space/P records\n"
                     "             the current joints, Backspace undoes, close the window to finish.\n"
                     "  --dump     write taught waypoints (one q per line, rad). Default\n"
                     "             /tmp/microi_mpc_taught.csv when --teach is on.\n"
                     "  --exclude  drop static pieces, e.g. <device_id>/base_link_016\n",
                     argv0);
    }

    mora::SE3 dynamicPose(double elapsed_s, const DynamicTrajectory& trajectory)
    {
        const double phase = 0.5 * (1.0 - std::cos(2.0 * M_PI * elapsed_s / kDynamicShuttlePeriodS));
        mora::SE3 tf = mora::SE3::Identity();
        tf.translation() = trajectory.start + phase * (trajectory.goal - trajectory.start);
        return tf;
    }

    void fillDynamicDefaultPose(JointPosition& pose) { pose = {1.5, 2.0, -0.9, 0.0, 0.0, 0.0}; }

    /// seq,time_s,object_name,m00..m33 per line (probe_dynamic_frames output).
    bool readDynamicFrames(const std::string& file, std::vector<RecordedDynamicFrame>* out)
    {
        std::ifstream in(file);
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
            {
                continue;
            }
            const auto fields = splitCsv(line);
            if (fields.size() != 2 + 1 + 16)
            {
                std::fprintf(stderr, "dynamic frame line needs seq,t,name,16 values: %s\n", line.c_str());
                return false;
            }
            const auto sequence = static_cast<std::uint64_t>(std::stoull(fields[0]));
            const double source_time_s = std::atof(fields[1].c_str());
            mora::SE3 tf = mora::SE3::Identity();
            for (int r = 0; r < 4; ++r)
            {
                for (int c = 0; c < 4; ++c)
                {
                    tf(r, c) = std::atof(fields[3 + 4 * r + c].c_str());
                }
            }
            if (out->empty() || out->back().sequence != sequence)
            {
                if (!out->empty() && sequence <= out->back().sequence)
                {
                    std::fprintf(stderr, "dynamic frame sequences must be contiguous and increasing\n");
                    return false;
                }
                RecordedDynamicFrame frame;
                frame.sequence = sequence;
                frame.source_time_s = source_time_s;
                out->push_back(std::move(frame));
            }
            else if (std::abs(out->back().source_time_s - source_time_s) > 1.0e-9)
            {
                std::fprintf(stderr, "dynamic rows in one sequence must share source_time_s\n");
                return false;
            }
            out->back().poses.push_back({fields[2], tf});
        }
        return !out->empty();
    }

    std::vector<RecordedDynamicFrame> makeSyntheticFrames()
    {
        std::vector<RecordedDynamicFrame> frames;
        const auto frame_count = static_cast<size_t>(std::round(kDynamicDurationS / kDynamicFramePeriodS)) + 1;
        frames.reserve(frame_count);
        for (size_t frame_index = 0; frame_index < frame_count; ++frame_index)
        {
            RecordedDynamicFrame frame;
            frame.sequence = frame_index + 1;
            frame.source_time_s = static_cast<double>(frame_index) * kDynamicFramePeriodS;
            for (const auto& trajectory : kDynamicTrajectories)
            {
                frame.poses.push_back({trajectory.object_name, dynamicPose(frame.source_time_s, trajectory)});
            }
            frames.push_back(std::move(frame));
        }
        return frames;
    }

    double indexedSamplePeriod(const std::vector<RecordedDynamicFrame>& frames, size_t point_count)
    {
        if (frames.size() < 2 || point_count < 2)
        {
            return kDynamicFramePeriodS;
        }
        const double duration_s = frames.back().source_time_s - frames.front().source_time_s;
        return duration_s > 0.0 ? duration_s / static_cast<double>(point_count - 1) : kDynamicFramePeriodS;
    }

    std::vector<mora::PathVisualizationSample> makeIndexedSamples(const std::vector<RecordedDynamicFrame>& frames,
                                                                  size_t point_count, double sample_period_s)
    {
        std::vector<mora::PathVisualizationSample> samples;
        if (frames.empty())
        {
            return samples;
        }
        samples.reserve(point_count);
        const double first_time_s = frames.front().source_time_s;
        size_t frame_index = 0;
        for (size_t point_index = 0; point_index < point_count; ++point_index)
        {
            const double point_time_s = static_cast<double>(point_index) * sample_period_s;
            while (frame_index + 1 < frames.size() &&
                   frames[frame_index + 1].source_time_s - first_time_s <= point_time_s + 1.0e-9)
            {
                ++frame_index;
            }
            mora::PathVisualizationSample sample;
            sample.object_poses = frames[frame_index].poses;
            sample.hud_lines.push_back("dynamic sequence: " + std::to_string(frames[frame_index].sequence));
            samples.push_back(std::move(sample));
        }
        return samples;
    }

    bool addDynamicShapes(const CollisionQuery& query, const std::vector<RecordedDynamicFrame>& frames,
                          const std::string& dynamic_shape, const mora::Vector3& dynamic_box_side,
                          double dynamic_sphere_radius)
    {
        if (dynamic_shape.empty() || frames.empty())
        {
            return true;
        }
        for (const auto& initial_pose : frames.front().poses)
        {
            std::shared_ptr<mora::ObjectsBase> dynamic_object;
            if (dynamic_shape == "box")
            {
                dynamic_object = std::make_shared<mora::BoxObject>(dynamic_box_side, initial_pose.tf_world_object);
            }
            else
            {
                dynamic_object =
                    std::make_shared<mora::SphereObject>(dynamic_sphere_radius, initial_pose.tf_world_object);
            }
            dynamic_object->SetName(initial_pose.object_name);
            dynamic_object->SetCollisionObjectType(mora::CollisionObjectType::kEnv);
            if (!query.scene().env->AddObject(dynamic_object))
            {
                std::fprintf(stderr, "MORA rejected dynamic %s %s\n", dynamic_shape.c_str(),
                             initial_pose.object_name.c_str());
                return false;
            }
        }
        return true;
    }
    std::vector<std::string> splitCsv(const std::string& csv)
    {
        std::vector<std::string> out;
        std::stringstream ss(csv);
        std::string field;
        while (std::getline(ss, field, ','))
        {
            if (!field.empty())
            {
                out.push_back(field);
            }
        }
        return out;
    }

    bool parseJoints(const std::string& csv, JointPosition& out)
    {
        std::stringstream ss(csv);
        std::string field;
        size_t i = 0;
        while (std::getline(ss, field, ',') && i < kAxes)
        {
            try
            {
                out[i++] = std::stod(field);
            }
            catch (const std::exception&)
            {
                return false;
            }
        }
        return i > 0;
    }

    std::vector<JointPosition> readPath(const std::string& path_file, bool decimate)
    {
        std::vector<JointPosition> raw;
        std::ifstream in(path_file);
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
            {
                continue;
            }
            JointPosition q{};
            if (!parseJoints(line, q))
            {
                continue;
            }
            raw.push_back(q);
        }
        if (!decimate || raw.size() <= kPathDecimateMinPoints)
        {
            return raw;
        }

        const size_t stride = std::max<size_t>(1, denseVizStride());
        std::vector<JointPosition> path;
        path.reserve(raw.size() / stride + 2);
        for (size_t i = 0; i < raw.size(); ++i)
        {
            if (i % stride == 0)
            {
                path.push_back(raw[i]);
            }
        }
        if (path.empty() || ((raw.size() - 1) % stride != 0))
        {
            path.push_back(raw.back());
        }
        return path;
    }

    /// Park every --partner robot at its fixed joints on the query's scene.
    /// Returns an error message, or "" on success.
    std::string parkPartners(CollisionQuery& query, const std::vector<std::pair<unsigned, JointPosition>>& partners)
    {
        for (const auto& entry : partners)
        {
            const auto robot = std::find_if(query.scene().robots.begin(), query.scene().robots.end(),
                                            [&](const std::shared_ptr<mora::Robot>& candidate)
                                            { return candidate->GetID() == entry.first; });
            if (robot == query.scene().robots.end())
            {
                std::string ids;
                for (const auto& candidate : query.scene().robots)
                {
                    ids += " " + std::to_string(candidate->GetID());
                }
                return "scene has no robot id " + std::to_string(entry.first) + " for --partner (ids:" + ids + ")";
            }
            const size_t partner_index = static_cast<size_t>(std::distance(query.scene().robots.begin(), robot));
            if (auto placed = query.setExternalRobotJoints(partner_index, entry.second, JointPosition{}); !placed.ok())
            {
                return "placing partner robot " + std::to_string(entry.first) + " failed: " + placed.message;
            }
            std::printf("partner robot %u parked at fixed joints\n", entry.first);
        }
        return {};
    }

    void fillPark(JointPosition& pose)
    {
        for (size_t i = 0; i < kAxes; ++i)
        {
            pose[i] = microi_mpc::robot_model::kDefaultC12aPark[i];
        }
    }

    mora::JointArray toMoraJoints(const JointPosition& pose, size_t dof)
    {
        mora::JointArray q(static_cast<Eigen::Index>(dof));
        for (size_t i = 0; i < dof; ++i)
        {
            q(static_cast<Eigen::Index>(i)) = i < kAxes ? pose[i] : 0.0;
        }
        return q;
    }

    JointPosition fromMoraJoints(const mora::JointArray& q)
    {
        JointPosition pose{};
        const size_t n = std::min(kAxes, static_cast<size_t>(q.size()));
        for (size_t i = 0; i < n; ++i)
        {
            pose[i] = q(static_cast<Eigen::Index>(i));
        }
        return pose;
    }

    std::string formatJoints(const JointPosition& q, size_t dof)
    {
        std::ostringstream os;
        os << std::setprecision(10);
        for (size_t i = 0; i < dof; ++i)
        {
            if (i > 0)
            {
                os << ',';
            }
            os << q[i];
        }
        return os.str();
    }

    double cbfMarginM(const std::vector<ContactRow>& contacts)
    {
        double h = 1e30;
        for (const auto& c : contacts)
        {
            h = std::min(h, c.h);
        }
        return h;
    }

    /// One parsed waypoint path as a dof x N MORA matrix (one point per
    /// column, which is what both --path and --track feed the viewer).
    mora::Matrix makeTrace(const std::vector<JointPosition>& path, size_t dof)
    {
        mora::Matrix trace(static_cast<Eigen::Index>(dof), static_cast<Eigen::Index>(path.size()));
        for (size_t k = 0; k < path.size(); ++k)
        {
            for (size_t j = 0; j < dof; ++j)
            {
                trace(static_cast<Eigen::Index>(j), static_cast<Eigen::Index>(k)) = path[k][j];
            }
        }
        return trace;
    }

#if defined(MORA_HAS_OSG)
    /// One primitive for the whole TCP path avoids per-segment small-feature
    /// culling at dense samples. MORA supplies FK in the configured user frame.
    osg::ref_ptr<osg::Group> makePathLine(const mora::RobotSharedPtr& robot,
                                        const std::vector<JointPosition>& path, size_t index, bool overlay)
    {
        osg::ref_ptr<osg::Vec3dArray> vertices = new osg::Vec3dArray;
        vertices->reserve(path.size());
        for (const auto& q : path)
        {
            const mora::SE3 world_tcp = robot->GetUserFrame() * robot->ComputeFK(toMoraJoints(q, robot->GetDOF()));
            const mora::Vector3 p = world_tcp.translation();
            if (!p.allFinite())
            {
                return nullptr;
            }
            vertices->push_back(osg::Vec3d(p.x(), p.y(), p.z()));
        }
        osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array;
        colors->push_back(index % 2 == 0 ? osg::Vec4(0.12f, 0.48f, 0.86f, 1.0f)
                                         : osg::Vec4(0.95f, 0.48f, 0.05f, 1.0f));
        osg::ref_ptr<osg::Geometry> geometry = new osg::Geometry;
        geometry->setVertexArray(vertices);
        geometry->setColorArray(colors, osg::Array::BIND_OVERALL);
        geometry->addPrimitiveSet(new osg::DrawArrays(path.size() == 1 ? GL_POINTS : GL_LINE_STRIP,
                                                     0, static_cast<GLsizei>(path.size())));
        geometry->setUseDisplayList(false);
        geometry->setUseVertexBufferObjects(true);
        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->addDrawable(geometry);
        osg::ref_ptr<osg::Group> line = new osg::Group;
        line->setName("TCP path " + std::to_string(index));
        line->addChild(geode);
        auto* state = line->getOrCreateStateSet();
        state->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
        state->setAttributeAndModes(new osg::LineWidth(3.0f), osg::StateAttribute::ON);
        state->setAttributeAndModes(new osg::Point(6.0f), osg::StateAttribute::ON);
        if (overlay)
        {
            state->setAttributeAndModes(new osg::Depth(osg::Depth::ALWAYS, 0.0, 1.0, false),
                                       osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
            state->setRenderBinDetails(20, "RenderBin", osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);
        }
        return line;
    }

    struct PlaybackCursor
    {
        size_t path = 0, point = 0, revision = 0;
    };

    osg::ref_ptr<osg::Geode> makeGoalMarkers(const mora::RobotSharedPtr& robot,
                                           const std::vector<JointPosition>& goals)
    {
        osg::ref_ptr<osg::Geode> node = new osg::Geode;
        for (size_t i = 0; i < goals.size(); ++i)
        {
            const mora::SE3 pose = robot->GetUserFrame() * robot->ComputeFK(toMoraJoints(goals[i], robot->GetDOF()));
            const auto p = pose.translation();
            osg::ref_ptr<osgText::Text> text = new osgText::Text;
            text->setText(std::to_string(i + 1));
            text->setPosition(osg::Vec3(p.x(), p.y(), p.z()));
            text->setCharacterSize(.025f);
            text->setAxisAlignment(osgText::TextBase::SCREEN);
            text->setColor(osg::Vec4(.75f, .05f, .12f, 1));
            text->setBackdropType(osgText::Text::OUTLINE);
            text->setBackdropColor(osg::Vec4(1, 1, 1, 1));
            node->addDrawable(text);
        }
        auto* state = node->getOrCreateStateSet();
        state->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
        state->setAttributeAndModes(new osg::Depth(osg::Depth::ALWAYS, 0, 1, false),
                                   osg::StateAttribute::ON | osg::StateAttribute::OVERRIDE);
        state->setRenderBinDetails(21, "RenderBin", osg::StateSet::OVERRIDE_RENDERBIN_DETAILS);
        return node;
    }

    class PathPlaybackHandler : public osgGA::GUIEventHandler
    {
       public:
        PathPlaybackHandler(mora::PathTrackingHandler* handler, std::shared_ptr<PlaybackCursor> cursor,
                            std::vector<double> periods, double speed)
            : handler_(handler), cursor_(std::move(cursor)), periods_(std::move(periods)), speed_(speed) {}

        bool playing() const { return playing_; }
        bool handle(const osgGA::GUIEventAdapter& ea, osgGA::GUIActionAdapter& action) override
        {
            if (ea.getEventType() == osgGA::GUIEventAdapter::KEYDOWN)
            {
                const int key = ea.getKey();
                if (key == osgGA::GUIEventAdapter::KEY_Space || key == 'r' || key == 'R')
                {
                    if (key != osgGA::GUIEventAdapter::KEY_Space ||
                        (!playing_ && cursor_->point + 1 >= handler_->GetPointCount()))
                    {
                        if (!handler_->Seek(0)) return true;
                        playing_ = true;
                    }
                    else playing_ = !playing_;
                    epoch_ = -1;
                    action.requestRedraw();
                    return true;
                }
                if (key == osgGA::GUIEventAdapter::KEY_Left || key == osgGA::GUIEventAdapter::KEY_Right)
                    playing_ = false;
                if (key == osgGA::GUIEventAdapter::KEY_Up || key == osgGA::GUIEventAdapter::KEY_Down)
                {
                    playing_ = true;
                    epoch_ = -1;
                }
                return false;
            }
            if (ea.getEventType() != osgGA::GUIEventAdapter::FRAME || !playing_) return false;
            const auto count = handler_->GetPointCount();
            if (!count) { playing_ = false; return false; }
            if (epoch_ < 0 || revision_ != cursor_->revision)
            {
                epoch_ = ea.getTime();
                anchor_ = cursor_->point;
                revision_ = cursor_->revision;
            }
            const double elapsed = std::max(0.0, ea.getTime() - epoch_);
            const double advance = std::floor(elapsed * speed_ / periods_.at(cursor_->path) + 1e-8);
            const size_t next = anchor_ + static_cast<size_t>(std::min(advance, double(count - 1 - anchor_)));
            if (next != cursor_->point)
            {
                if (!handler_->Seek(next)) { playing_ = false; return false; }
                revision_ = cursor_->revision;
                action.requestRedraw();
            }
            if (next + 1 == count) playing_ = false;
            return false;
        }

       private:
        mora::PathTrackingHandler* handler_;
        std::shared_ptr<PlaybackCursor> cursor_;
        std::vector<double> periods_;
        double speed_, epoch_ = -1;
        size_t anchor_ = 0, revision_ = 0;
        bool playing_ = true;
    };

    void installPathLines(mora::PathVisualizationBuilder& builder, osg::Group& root,
                          const std::vector<osg::ref_ptr<osg::Group>>& lines,
                          std::shared_ptr<PlaybackCursor> cursor = {})
    {
        // This static --path branch has no indexed-object callback to preserve.
        // Keep the SDK's stepping, robot placement and HUD; replace only its lines.
        const auto native_traces = builder.GetHandler()->GetTrace();
        for (const auto& trace : native_traces)
        {
            if (trace)
            {
                trace->setNodeMask(0);
                // Native point traces can share many parents. A hidden trace
                // still participates in OSG's all-node setup traversals; detach
                // it after installing our replacement, retaining handler refs.
                const auto parents = trace->getParents();
                for (auto* parent : parents) parent->removeChild(trace);
            }
        }
        for (size_t i = 0; i < lines.size(); ++i)
        {
            lines[i]->setNodeMask(i == 0 ? ~0u : 0u);
            root.addChild(lines[i]);
        }
        builder.GetHandler()->SetPointChangeCallback(
            [native_traces, lines, cursor](size_t path_index, size_t point_index, const std::vector<std::string>**)
            {
                if (path_index >= lines.size())
                {
                    return false;
                }
                for (const auto& trace : native_traces)
                {
                    if (trace)
                    {
                        trace->setNodeMask(0);
                    }
                }
                for (size_t i = 0; i < lines.size(); ++i)
                {
                    lines[i]->setNodeMask(i == path_index ? ~0u : 0u);
                }
                if (cursor)
                {
                    cursor->path = path_index;
                    cursor->point = point_index;
                    ++cursor->revision;
                }
                return true;
            });
    }
#endif

    std::string marginLabel(const std::string& file, size_t step, double h, double safe_distance_m)
    {
        char buf[192];
        std::snprintf(buf, sizeof(buf), "%s  step %zu  h %+.1f mm  (safe %.1f mm)", file.c_str(), step, h * 1000.0,
                      safe_distance_m * 1000.0);
        return buf;
    }

    /// Fill per-sample HUD labels with the CBF margin; `query` must already
    /// hold the partner poses for the columns it is called with. Returns the
    /// worst margin over the path (1e30 when nothing was measurable).
    double buildMarginLabels(CollisionQuery& query, const std::vector<JointPosition>& path, const std::string& file,
                             double safe_distance_m, bool per_point_info, std::vector<std::string>& labels)
    {
        labels.assign(path.size(), file);
        double worst = 1e30;
        for (size_t k = 0; k < path.size(); ++k)
        {
            std::vector<ContactRow> contacts;
            if (!per_point_info || !query.query(path[k], contacts).ok())
            {
                continue;
            }
            const double h = cbfMarginM(contacts);
            if (h < 1e29)
            {
                worst = std::min(worst, h);
                labels[k] = marginLabel(file, k, h, safe_distance_m);
            }
        }
        return worst;
    }

    /// Open an indexed track at sample N instead of 0 (offline capture).
    void applySeek(mora::PathVisualizationBuilder& builder, long seek_index)
    {
        if (seek_index <= 0 || builder.GetHandler() == nullptr)
        {
            return;
        }
        if (builder.GetHandler()->Seek(static_cast<std::size_t>(seek_index)))
        {
            std::printf("seeking to sample %ld\n", seek_index);
        }
        else
        {
            std::fprintf(stderr, "sample %ld is out of range; starting at 0\n", seek_index);
        }
    }

    double cbfMarginMm(CollisionQuery& query, const JointPosition& q)
    {
        std::vector<ContactRow> contacts;
        if (!query.query(q, contacts).ok() || contacts.empty())
        {
            return 1e30;
        }
        return cbfMarginM(contacts) * 1000.0;
    }

    void writeTaughtCsv(const std::string& path, const std::vector<JointPosition>& waypoints, size_t dof)
    {
        std::ofstream out(path);
        out << "# joint waypoints [rad], one configuration per line\n";
        for (const auto& q : waypoints)
        {
            out << formatJoints(q, dof) << '\n';
        }
    }

    void printTaught(const std::vector<JointPosition>& waypoints, size_t dof)
    {
        std::printf("taught %zu waypoint(s) [rad]:\n", waypoints.size());
        for (size_t i = 0; i < waypoints.size(); ++i)
        {
            std::printf("  %zu  %s\n", i, formatJoints(waypoints[i], dof).c_str());
        }
    }

#if defined(MORA_HAS_OSG)
    class RecordWaypointHandler : public osgGA::GUIEventHandler
    {
       public:
        RecordWaypointHandler(const mora::RobotSharedPtr& robot, CollisionQuery* query, double safe_m, size_t dof,
                              std::vector<JointPosition>* waypoints, std::string dump_path)
            : robot_(robot),
              query_(query),
              safe_m_(safe_m),
              dof_(dof),
              waypoints_(waypoints),
              dump_path_(std::move(dump_path))
        {
        }

        bool handle(const osgGA::GUIEventAdapter& ea, osgGA::GUIActionAdapter&) override
        {
            if (ea.getEventType() != osgGA::GUIEventAdapter::KEYDOWN)
            {
                return false;
            }
            const int key = ea.getKey();
            if (key == osgGA::GUIEventAdapter::KEY_Space || key == osgGA::GUIEventAdapter::KEY_P)
            {
                record();
                return true;
            }
            if (key == osgGA::GUIEventAdapter::KEY_BackSpace || key == osgGA::GUIEventAdapter::KEY_Minus)
            {
                undo();
                return true;
            }
            return false;
        }

       private:
        void record()
        {
            const JointPosition q = fromMoraJoints(robot_->GetCurrentJointPosition());
            waypoints_->push_back(q);
            const double h_mm = cbfMarginMm(*query_, q);
            std::printf("recorded #%zu  %s", waypoints_->size(), formatJoints(q, dof_).c_str());
            if (h_mm < 1e29)
            {
                std::printf("  h %+.1f mm (safe %.1f mm)", h_mm, safe_m_ * 1000.0);
            }
            std::printf("\n");
            std::fflush(stdout);
            if (!dump_path_.empty())
            {
                writeTaughtCsv(dump_path_, *waypoints_, dof_);
            }
        }

        void undo()
        {
            if (waypoints_->empty())
            {
                std::printf("nothing to undo\n");
                std::fflush(stdout);
                return;
            }
            waypoints_->pop_back();
            std::printf("undo, %zu waypoint(s) left\n", waypoints_->size());
            std::fflush(stdout);
            if (!dump_path_.empty())
            {
                writeTaughtCsv(dump_path_, *waypoints_, dof_);
            }
        }

        mora::RobotSharedPtr robot_;
        CollisionQuery* query_;
        double safe_m_;
        size_t dof_;
        std::vector<JointPosition>* waypoints_;
        std::string dump_path_;
    };

    int runTeachPendant(const mora::PlanEnvironmentSharedPtr& env, const mora::RobotSharedPtr& robot,
                        CollisionQuery& query, const JointPosition& start, const std::string& dump_path, double safe_m,
                        int window_w, int window_h)
    {
        const size_t dof = static_cast<size_t>(robot->GetDOF());
        robot->SetJointPosition(toMoraJoints(start, dof));

        std::vector<JointPosition> waypoints;
        const unsigned robot_id = robot->GetID();
        const std::unordered_set<unsigned> moving{robot_id};

        osg::ref_ptr<osg::Group> root = new osg::Group();
        root->addChild(mora::CreateOsgCoordinate(mora::SE3::Identity()));
        mora::LoadEnv(env, root, moving);

        auto* drag = new mora::DragRobotHandler(env, {robot_id}, 0.005, 0.05, 0.05);
        root->addChild(drag->GetRobot());
        for (const auto& ee_frame : drag->GetEndEffectorFrame())
        {
            root->addChild(ee_frame);
        }
        for (const auto& user_frame : drag->GetUserFrame())
        {
            root->addChild(user_frame);
        }

        osg::ref_ptr<osg::Camera> hud = mora::CreateHUDCamera(0, 800, 0, 600);
        osg::ref_ptr<osg::Geode> text = new osg::Geode();
        text->addDrawable(drag->GetScreenInfo());
        hud->addChild(text);
        root->addChild(hud);

        osg::ref_ptr<RecordWaypointHandler> recorder =
            new RecordWaypointHandler(robot, &query, safe_m, dof, &waypoints, dump_path);

        osgViewer::Viewer viewer;
        viewer.setSceneData(root);
        viewer.addEventHandler(drag);
        viewer.addEventHandler(recorder);
        viewer.addEventHandler(new mora::EscapeHandler());
        viewer.getCamera()->setClearColor(osg::Vec4{0.95f, 1.0f, 1.0f, 1.0f});
        viewer.setUpViewInWindow(100, 100, window_w, window_h);

        std::printf(
            "MORA teaching pendant on this cell (same geometry as scene_viz).\n"
            "  1-6 / Shift+1-6  jog joints\n"
            "  A/D Q/E S/W      jog TCP; hold Shift to rotate\n"
            "  R                switch jog frame    H help\n"
            "  Space or P       record current joints\n"
            "  Backspace        undo last waypoint\n"
            "  close / Esc      finish and print the list\n");
        if (!dump_path.empty())
        {
            std::printf("waypoints will be written to %s\n", dump_path.c_str());
        }
        std::fflush(stdout);

        viewer.run();

        if (waypoints.empty())
        {
            const JointPosition last = fromMoraJoints(robot->GetCurrentJointPosition());
            std::printf("no Space/P record; last pose after jogging:\n  0  %s\n", formatJoints(last, dof).c_str());
            waypoints.push_back(last);
            if (!dump_path.empty())
            {
                writeTaughtCsv(dump_path, waypoints, dof);
            }
        }
        printTaught(waypoints, dof);
        if (!dump_path.empty())
        {
            std::printf("wrote %s\n", dump_path.c_str());
        }
        return 0;
    }
#else
    int runTeachPendant(const mora::PlanEnvironmentSharedPtr& env, const mora::RobotSharedPtr& robot,
                        CollisionQuery& query, const JointPosition& start, const std::string& dump_path, double safe_m,
                        int, int)
    {
        const size_t dof = static_cast<size_t>(robot->GetDOF());
        robot->SetJointPosition(toMoraJoints(start, dof));
        std::printf(
            "MORA RobotTeachingPendant (rebuild scene_viz with OSG to record by Space).\n"
            "Jog, then close the window to keep this pose. Repeat from the prompt.\n");
        std::fflush(stdout);

        std::vector<JointPosition> waypoints;
        while (true)
        {
            mora::RobotTeachingPendant(env, {robot->GetID()});
            const JointPosition q = fromMoraJoints(robot->GetCurrentJointPosition());
            waypoints.push_back(q);
            const double gap = clearanceMm(query, q);
            std::printf("recorded #%zu  %s", waypoints.size(), formatJoints(q, dof).c_str());
            if (gap < 1e29)
            {
                std::printf("  clearance %+.1f mm", gap);
            }
            std::printf("\n");
            if (!dump_path.empty())
            {
                writeTaughtCsv(dump_path, waypoints, dof);
            }
            std::printf("[Enter] next pose   u undo   q done: ");
            std::fflush(stdout);
            std::string line;
            if (!std::getline(std::cin, line) || line == "q" || line == "Q")
            {
                break;
            }
            if (line == "u" || line == "U")
            {
                waypoints.pop_back();
                std::printf("undo, %zu waypoint(s) left\n", waypoints.size());
            }
        }
        printTaught(waypoints, dof);
        if (!dump_path.empty())
        {
            writeTaughtCsv(dump_path, waypoints, dof);
            std::printf("wrote %s\n", dump_path.c_str());
        }
        return 0;
    }
#endif

}  // namespace

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        usage(argv[0]);
        return 2;
    }

    const std::string scene_dir = argv[1];
    JointPosition pose{};
    std::vector<std::string> path_files;
    std::vector<std::pair<unsigned, std::string>> track_files;
    std::vector<std::pair<unsigned, JointPosition>> partner_poses;
    bool have_pose = false;
    bool teach = false;
    std::string dump_path;
    CollisionQuery::Config cfg;
    cfg.activation_distance_m = 0.15;
    SceneLoader::Options load_options;
    bool per_point_info = true;
    bool highlight_collisions = true;
    bool decimate_paths = true;
    bool trace_overlay = false;
    bool autoplay = false;
    std::string targets_file;
    std::vector<double> sample_periods;
    double playback_speed = 1.0;
    std::string dynamic_file;
    std::string dynamic_shape;
    std::string dynamic_size_csv;
    int window_w = 1600;
    int window_h = 1000;
    long seek_index = 0;

    for (int i = 2; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const bool has_value = (i + 1 < argc);
        if (arg == "--pose" && has_value)
        {
            have_pose = parseJoints(argv[++i], pose);
        }
        else if (arg == "--path" && has_value)
        {
            path_files.push_back(argv[++i]);
        }
        else if (arg == "--track" && has_value)
        {
            const std::string value = argv[++i];
            const auto colon = value.find(':');
            if (colon == std::string::npos || colon == 0 || colon + 1 >= value.size())
            {
                std::fprintf(stderr, "--track takes ID:file.csv\n");
                return 2;
            }
            track_files.emplace_back(static_cast<unsigned>(std::stoul(value.substr(0, colon))),
                                     value.substr(colon + 1));
        }
        else if (arg == "--partner" && has_value)
        {
            const std::string value = argv[++i];
            const auto colon = value.find(':');
            if (colon == std::string::npos || colon == 0 || colon + 1 >= value.size())
            {
                std::fprintf(stderr, "--partner takes ID:j1,..,jN\n");
                return 2;
            }
            JointPosition joints{};
            if (!parseJoints(value.substr(colon + 1), joints))
            {
                std::fprintf(stderr, "--partner joints must parse: %s\n", value.c_str());
                return 2;
            }
            partner_poses.emplace_back(static_cast<unsigned>(std::stoul(value.substr(0, colon))), joints);
        }
        else if (arg == "--teach")
        {
            teach = true;
        }
        else if (arg == "--dump" && has_value)
        {
            dump_path = argv[++i];
        }
        else if (arg == "--activation" && has_value)
        {
            cfg.activation_distance_m = std::atof(argv[++i]);
        }
        else if (arg == "--safe" && has_value)
        {
            cfg.safe_distance_m = std::atof(argv[++i]);
        }
        else if (arg == "--exclude" && has_value)
        {
            load_options.excluded_static_pieces = splitCsv(argv[++i]);
        }
        else if (arg == "--no-tools")
        {
            load_options.load_flange_tools = false;
        }
        else if (arg == "--no-info")
        {
            per_point_info = false;
        }
        else if (arg == "--no-collision")
        {
            highlight_collisions = false;
        }
        else if (arg == "--no-decimate")
        {
            decimate_paths = false;
        }
        else if (arg == "--trace-overlay")
        {
            trace_overlay = true;
        }
        else if (arg == "--play")
        {
            autoplay = true;
            decimate_paths = false;
        }
        else if (arg == "--targets" && has_value)
        {
            targets_file = argv[++i];
        }
        else if ((arg == "--sample-period" || arg == "--speed") && has_value)
        {
            char* end = nullptr;
            const double value = std::strtod(argv[++i], &end);
            if (*end || !std::isfinite(value) || value <= 0)
            {
                std::fprintf(stderr, "%s requires a finite positive number\n", arg.c_str());
                return 2;
            }
            if (arg == "--speed") playback_speed = value;
            else sample_periods.push_back(value);
        }
        else if (arg == "--dynamic" && has_value)
        {
            dynamic_file = argv[++i];
        }
        else if (arg == "--dynamic-shape" && has_value)
        {
            dynamic_shape = argv[++i];
            if (dynamic_shape != "box" && dynamic_shape != "sphere")
            {
                std::fprintf(stderr, "--dynamic-shape must be box or sphere\n");
                return 2;
            }
        }
        else if (arg == "--dynamic-size" && has_value)
        {
            dynamic_size_csv = argv[++i];
        }
        else if (arg == "--seek" && has_value)
        {
            seek_index = std::atol(argv[++i]);
            if (seek_index < 0)
            {
                std::fprintf(stderr, "--seek must be non-negative\n");
                return 2;
            }
        }
        else if (arg == "--window" && has_value)
        {
            const auto wh = splitCsv(argv[++i]);
            if (wh.size() != 2)
            {
                usage(argv[0]);
                return 2;
            }
            window_w = std::atoi(wh[0].c_str());
            window_h = std::atoi(wh[1].c_str());
        }
        else
        {
            usage(argv[0]);
            return 2;
        }
    }

    if (!track_files.empty() && !path_files.empty())
    {
        std::fprintf(stderr, "--track and --path are different modes; use one of them\n");
        return 2;
    }
    if (!track_files.empty() && teach)
    {
        std::fprintf(stderr, "--track cannot be combined with --teach\n");
        return 2;
    }
    if (trace_overlay && (path_files.empty() || !track_files.empty() || teach ||
                          !dynamic_file.empty() || !dynamic_shape.empty()))
    {
        std::fprintf(stderr, "--trace-overlay requires static --path replay\n");
        return 2;
    }
    if ((autoplay || !targets_file.empty()) && (path_files.empty() || !track_files.empty() || teach ||
                     !dynamic_file.empty() || !dynamic_shape.empty()))
    {
        std::fprintf(stderr, "--play and --targets require static --path replay\n");
        return 2;
    }
    if (sample_periods.size() > 1 && sample_periods.size() != path_files.size())
    {
        std::fprintf(stderr, "supply one --sample-period for all paths or one per --path\n");
        return 2;
    }
    if (sample_periods.empty()) sample_periods.push_back(.004);
    if (sample_periods.size() == 1) sample_periods.resize(path_files.size(), sample_periods.front());

    mora::Vector3 dynamic_box_side = kDynamicBoxSide;
    double dynamic_sphere_radius = kDynamicSphereRadius;
    if (!dynamic_size_csv.empty())
    {
        const auto values = splitCsv(dynamic_size_csv);
        if (values.size() != 1 && values.size() != 3)
        {
            std::fprintf(stderr, "--dynamic-size takes one value or x,y,z\n");
            return 2;
        }
        mora::Vector3 sides;
        for (size_t k = 0; k < 3; ++k)
        {
            sides[static_cast<Eigen::Index>(k)] = std::atof(values[values.size() == 1 ? 0 : k].c_str());
        }
        if (!(sides.minCoeff() > 0.0))
        {
            std::fprintf(stderr, "--dynamic-size must be positive\n");
            return 2;
        }
        dynamic_box_side = sides;
        dynamic_sphere_radius = sides.x();
    }

    auto loaded = SceneLoader::load(scene_dir, 0u, load_options);
    if (!loaded.ok())
    {
        std::fprintf(stderr, "scene load failed: %s\n", loaded.message.c_str());
        return 1;
    }
    const auto env = loaded.value.env;
    const size_t dof = loaded.value.robot->GetDOF();
    std::printf("scene: %d static pieces, %zu flange tools, DOF %zu\n", loaded.value.num_static_pieces,
                loaded.value.flange_tools.size(), dof);
    for (const auto& dropped : loaded.value.excluded_pieces)
    {
        std::printf("  excluded %s\n", dropped.c_str());
    }

    if ((!dynamic_file.empty() || !dynamic_shape.empty()) && !teach && track_files.empty())
    {
        std::vector<RecordedDynamicFrame> frames;
        if (!dynamic_file.empty() && !readDynamicFrames(dynamic_file, &frames))
        {
            std::fprintf(stderr, "no frames parsed from %s\n", dynamic_file.c_str());
            return 1;
        }

        CollisionQuery dynamic_query;
        if (auto init = dynamic_query.initialize(std::move(loaded.value), cfg); !init.ok())
        {
            std::fprintf(stderr, "query init failed: %s\n", init.message.c_str());
            return 1;
        }
        if (const auto error = parkPartners(dynamic_query, partner_poses); !error.empty())
        {
            std::fprintf(stderr, "%s\n", error.c_str());
            return 1;
        }
        if (!dynamic_shape.empty())
        {
            if (!have_pose)
            {
                fillDynamicDefaultPose(pose);
            }
            if (frames.empty())
            {
                frames = makeSyntheticFrames();
            }
            for (const auto& initial_pose : frames.front().poses)
            {
                std::shared_ptr<mora::ObjectsBase> dynamic_object;
                if (dynamic_shape == "box")
                {
                    dynamic_object = std::make_shared<mora::BoxObject>(dynamic_box_side, initial_pose.tf_world_object);
                }
                else
                {
                    dynamic_object =
                        std::make_shared<mora::SphereObject>(dynamic_sphere_radius, initial_pose.tf_world_object);
                }
                dynamic_object->SetName(initial_pose.object_name);
                dynamic_object->SetCollisionObjectType(mora::CollisionObjectType::kEnv);
                if (!dynamic_query.scene().env->AddObject(dynamic_object))
                {
                    std::fprintf(stderr, "MORA rejected dynamic %s %s\n", dynamic_shape.c_str(),
                                 initial_pose.object_name.c_str());
                    return 1;
                }
            }
        }

        mora::PathVisualizationConfig viz(env);
        viz.SetWindow(100, 100, window_w, window_h);
        mora::VectorOfMatrix traces;
        for (const auto& file : path_files)
        {
            const auto path = readPath(file, decimate_paths);
            if (path.size() < 2)
            {
                std::fprintf(stderr, "dynamic path needs at least two waypoints: %s\n", file.c_str());
                return 1;
            }
            traces.push_back(makeTrace(path, dof));
        }
        if (traces.empty())
        {
            const size_t point_count = std::max<size_t>(2, frames.size());
            mora::Matrix trace(static_cast<Eigen::Index>(dof), static_cast<Eigen::Index>(point_count));
            for (size_t j = 0; j < dof; ++j)
            {
                trace.row(static_cast<Eigen::Index>(j)).setConstant(pose[j]);
            }
            traces.push_back(std::move(trace));
        }
        const unsigned robot_id = dynamic_query.scene().robot->GetID();
        std::vector<mora::PathVisualizationTrack> tracks;
        tracks.reserve(traces.size());
        for (auto& trace : traces)
        {
            mora::PathVisualizationTrack track;
            const size_t point_count = static_cast<size_t>(trace.cols());
            const double sample_period_s = indexedSamplePeriod(frames, point_count);
            track.robot_paths.emplace(robot_id, std::move(trace));
            track.samples = makeIndexedSamples(frames, point_count, sample_period_s);
            tracks.push_back(std::move(track));
        }
        viz.SetTracks(std::move(tracks));
        mora::PathVisualizationBuilder builder(viz);
        osg::ref_ptr<osg::Group> root;
        try
        {
            root = builder.BuildScene();
        }
        catch (const std::exception& error)
        {
            std::fprintf(stderr, "MORA rejected visualization track: %s\n", error.what());
            return 1;
        }
        if (!dynamic_file.empty() && !path_files.empty())
        {
            std::printf("replaying %zu MORA indexed track(s): robot and dynamic objects advance atomically\n",
                        path_files.size());
        }
        else if (!dynamic_shape.empty())
        {
            std::printf("showing four MORA %s tracks; Left/Right steps the 20 Hz samples\n", dynamic_shape.c_str());
        }
        else
        {
            std::printf("replaying dynamic frames at the stream's own pace; close the window to exit\n");
        }
        applySeek(builder, seek_index);
        builder.RunViewer();
        return 0;
    }
    if (!teach && path_files.empty() && track_files.empty() && !have_pose)
    {
        std::printf("no --pose / --path / --track / --teach given; showing the empty scene\n");
        mora::ShowEnv(env);
        return 0;
    }

    if (teach && !path_files.empty())
    {
        std::fprintf(stderr, "--teach cannot be combined with --path\n");
        return 2;
    }

    const unsigned robot_id = loaded.value.robot->GetID();
    CollisionQuery query;
    if (auto init = query.initialize(std::move(loaded.value), cfg); !init.ok())
    {
        std::fprintf(stderr, "query init failed: %s\n", init.message.c_str());
        return 1;
    }

    if (const auto error = parkPartners(query, partner_poses); !error.empty())
    {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }

    if (teach)
    {
        if (!have_pose)
        {
            fillPark(pose);
        }
        if (dump_path.empty())
        {
            dump_path = "/tmp/microi_mpc_taught.csv";
        }
        return runTeachPendant(query.scene().env, query.scene().robot, query, pose, dump_path, cfg.safe_distance_m,
                               window_w, window_h);
    }

    if (!track_files.empty())
    {
        // Multi-arm scenes: all --track paths form ONE indexed track and every
        // robot advances to the same column, so the arms that ran together in
        // the demo stay synchronized in the viewer (MORA drives every robot id
        // listed in robot_paths). MORA robot ids are the robot_arm order.
        std::map<unsigned, std::vector<JointPosition>> paths_by_robot;
        size_t point_count = 0;
        for (const auto& entry : track_files)
        {
            const unsigned track_id = entry.first;
            const std::string& file = entry.second;
            const auto robot = std::find_if(query.scene().robots.begin(), query.scene().robots.end(),
                                            [&](const std::shared_ptr<mora::Robot>& candidate)
                                            { return candidate->GetID() == track_id; });
            if (robot == query.scene().robots.end())
            {
                std::fprintf(stderr, "scene has no robot id %u for %s (ids:", track_id, file.c_str());
                for (const auto& candidate : query.scene().robots)
                {
                    std::fprintf(stderr, " %u", candidate->GetID());
                }
                std::fprintf(stderr, ")\n");
                return 1;
            }
            const auto path = readPath(file, decimate_paths);
            if (path.size() < 2)
            {
                std::fprintf(stderr, "track path needs at least two waypoints: %s\n", file.c_str());
                return 1;
            }
            if (point_count == 0)
            {
                point_count = path.size();
            }
            else if (path.size() != point_count)
            {
                std::fprintf(stderr, "all --track paths must have equal length (%zu vs %zu)\n", point_count,
                             path.size());
                return 1;
            }
            if ((*robot)->GetDOF() != dof)
            {
                std::fprintf(stderr, "robot id %u has DOF %zu, viewer built for %zu\n", track_id, (*robot)->GetDOF(),
                             dof);
                return 1;
            }
            paths_by_robot.emplace(track_id, path);
        }

        // HUD margins for the controlled arm, with every partner arm moved to
        // the same column first so h is the margin of the real scene, not of
        // the partners' loaded pose.
        std::vector<std::string> hud;
        if (per_point_info && paths_by_robot.count(robot_id) > 0)
        {
            const auto& controlled_path = paths_by_robot.at(robot_id);
            std::string controlled_file;
            for (const auto& entry : track_files)
            {
                if (entry.first == robot_id)
                {
                    controlled_file = entry.second;
                }
            }
            hud.resize(point_count);
            double worst = 1e30;
            for (size_t k = 0; k < point_count; ++k)
            {
                for (const auto& [partner_id, partner_path] : paths_by_robot)
                {
                    if (partner_id == robot_id)
                    {
                        continue;
                    }
                    const auto partner = std::find_if(query.scene().robots.begin(), query.scene().robots.end(),
                                                      [&](const std::shared_ptr<mora::Robot>& candidate)
                                                      { return candidate->GetID() == partner_id; });
                    const size_t partner_index =
                        static_cast<size_t>(std::distance(query.scene().robots.begin(), partner));
                    if (auto placed = query.setExternalRobotJoints(partner_index, partner_path[k], JointPosition{});
                        !placed.ok())
                    {
                        std::fprintf(stderr, "setting partner robot %u failed: %s\n", partner_id,
                                     placed.message.c_str());
                        return 1;
                    }
                }
                std::vector<ContactRow> contacts;
                if (query.query(controlled_path[k], contacts).ok())
                {
                    const double h = cbfMarginM(contacts);
                    if (h < 1e29)
                    {
                        worst = std::min(worst, h);
                        hud[k] = marginLabel(controlled_file, k, h, cfg.safe_distance_m);
                    }
                }
                if (hud[k].empty())
                {
                    hud[k] = controlled_file + "  step " + std::to_string(k);
                }
            }
            std::printf("controlled arm: %zu waypoints, worst h %+.1f mm (safe %.1f mm)\n", point_count,
                        worst < 1e29 ? worst * 1000.0 : 0.0, cfg.safe_distance_m * 1000.0);
        }

        mora::PathVisualizationTrack track;
        for (const auto& [track_id, path] : paths_by_robot)
        {
            track.robot_paths.emplace(track_id, makeTrace(path, dof));
        }
        if (!dynamic_file.empty() || !dynamic_shape.empty())
        {
            std::vector<RecordedDynamicFrame> frames;
            if (!dynamic_file.empty() && !readDynamicFrames(dynamic_file, &frames))
            {
                std::fprintf(stderr, "no frames parsed from %s\n", dynamic_file.c_str());
                return 1;
            }
            if (!dynamic_shape.empty() && frames.empty())
            {
                frames = makeSyntheticFrames();
            }
            if (!addDynamicShapes(query, frames, dynamic_shape, dynamic_box_side, dynamic_sphere_radius))
            {
                return 1;
            }
            if (!frames.empty())
            {
                const double sample_period_s = indexedSamplePeriod(frames, point_count);
                track.samples = makeIndexedSamples(frames, point_count, sample_period_s);
            }
        }

        std::vector<mora::PathVisualizationTrack> tracks;
        tracks.push_back(std::move(track));
        mora::PathVisualizationConfig viz(env);
        viz.SetTracks(std::move(tracks)).SetWindow(100, 100, window_w, window_h);
        if (highlight_collisions)
        {
            const double highlight_m = cfg.safe_distance_m > 0.0 ? cfg.safe_distance_m : 0.001;
            viz.EnableCollision(highlight_m);
            std::printf("collision highlight when env gap < %.1f mm (same --safe as CBF)\n", highlight_m * 1000.0);
        }
        if (per_point_info && !hud.empty())
        {
            std::vector<std::vector<std::string>> hud_by_track;
            hud_by_track.push_back(std::move(hud));
            viz.SetUserData({{robot_id, std::move(hud_by_track)}});
        }
        std::printf("animating %zu robot(s) as one synchronized track; Left / Right step, close the window to exit\n",
                    track_files.size());
        mora::PathVisualizationBuilder builder(viz);
        try
        {
            builder.BuildScene();
        }
        catch (const std::exception& error)
        {
            std::fprintf(stderr, "MORA rejected visualization track: %s\n", error.what());
            return 1;
        }
        applySeek(builder, seek_index);
        builder.RunViewer();
        return 0;
    }

    if (!path_files.empty())
    {
        // MORA takes one waypoint per column, and one matrix per path; the viewer
        // plays one path at a time and Up / Down switch between them.
        mora::VectorOfMatrix traces;
        std::vector<std::vector<std::string>> hud;
#if defined(MORA_HAS_OSG)
        std::vector<osg::ref_ptr<osg::Group>> path_lines;
#endif
        for (const auto& file : path_files)
        {
            const auto path = readPath(file, decimate_paths);
            if (path.empty())
            {
                std::fprintf(stderr, "no waypoints parsed from %s\n", file.c_str());
                return 1;
            }
            // Recomputing the clearance here keeps the number on screen tied to
            // the same geometry the CBF rows came from.
            std::vector<std::string> labels;
            const double worst = buildMarginLabels(query, path, file, cfg.safe_distance_m, per_point_info, labels);
            std::printf("%s: %zu waypoints", file.c_str(), path.size());
            if (per_point_info && worst < 1e29)
                std::printf(", worst h %+.1f mm (safe %.1f mm)", worst * 1000.0, cfg.safe_distance_m * 1000.0);
            std::printf("\n");
            traces.push_back(makeTrace(path, dof));
            hud.push_back(std::move(labels));
#if defined(MORA_HAS_OSG)
            auto line = makePathLine(query.scene().robot, path, path_lines.size(), trace_overlay);
            if (!line)
            {
                std::fprintf(stderr, "non-finite TCP position in %s\n", file.c_str());
                return 1;
            }
            path_lines.push_back(std::move(line));
#endif
        }

        std::printf(
            "animating %zu path(s); Up / Down switch path, Left / Right step,"
            " T toggles the info line, close the window to exit\n",
            traces.size());
        mora::PathVisualizationConfig viz(env);
        viz.SetMultiRobotPaths(traces).SetWindow(100, 100, window_w, window_h).DisableDownsample();
        if (highlight_collisions)
        {
            const double highlight_m = cfg.safe_distance_m > 0.0 ? cfg.safe_distance_m : 0.001;
            viz.EnableCollision(highlight_m);
            std::printf("collision highlight when env gap < %.1f mm (same --safe as CBF)\n", highlight_m * 1000.0);
        }
        if (per_point_info)
        {
            viz.SetUserData({{robot_id, hud}});
        }
#if defined(MORA_HAS_OSG)
        mora::PathVisualizationBuilder builder(viz);
        auto root = builder.BuildScene();
        auto cursor = std::make_shared<PlaybackCursor>();
        installPathLines(builder, *root, path_lines, cursor);
        if (!targets_file.empty())
        {
            const auto goals = readPath(targets_file, false);
            if (goals.empty()) { std::fprintf(stderr, "no targets in %s\n", targets_file.c_str()); return 1; }
            root->addChild(makeGoalMarkers(query.scene().robot, goals));
        }
        applySeek(builder, seek_index);
        std::printf("continuous TCP line: %s; only the selected path is visible\n",
                    trace_overlay ? "overlay (visible through objects)" : "depth tested");
        if (autoplay)
        {
            osgViewer::Viewer viewer;
            viewer.setThreadingModel(osgViewer::Viewer::SingleThreaded);
            viewer.setSceneData(root);
            viewer.addEventHandler(new PathPlaybackHandler(builder.GetHandler(), cursor, sample_periods, playback_speed));
            viewer.addEventHandler(builder.GetHandler());
            viewer.addEventHandler(new mora::EscapeHandler());
            auto* camera = new osgGA::TrackballManipulator;
            const auto bound = root->getBound();
            const osg::Vec3d center = bound.center();
            const double radius = std::max(0.5, double(bound.radius()));
            camera->setHomePosition(center + osg::Vec3d(1.4, -1.8, 1.1) * radius, center, osg::Vec3d(0, 0, 1));
            viewer.setCameraManipulator(camera);
            viewer.getCamera()->setClearColor(osg::Vec4{0.95f, 1.0f, 1.0f, 1.0f});
            viewer.setUpViewInWindow(100, 100, window_w, window_h);
            std::printf("autoplay %.3gx: Space pause/resume, R restart, Up/Down select path, Left/Right pause and step\n",
                        playback_speed);
            viewer.run();
        }
        else builder.RunViewer();
#else
        mora::ShowPathUnified(viz);
#endif
        return 0;
    }

    std::vector<ContactRow> contacts;
    const auto n = query.query(pose, contacts);
    if (!n.ok())
    {
        std::fprintf(stderr, "query failed: %s\n", n.message.c_str());
        return 1;
    }

    std::vector<microi_mpc::cbf::CbfRow> rows;
    (void)query.toJointGradients(pose, contacts, rows);

    mora::VectorOfVec3 witnesses;
    witnesses.reserve(contacts.size());
    std::printf("%d active pairs within %.3f m:\n", n.value, cfg.activation_distance_m);
    for (size_t i = 0; i < contacts.size(); ++i)
    {
        std::printf("  h=%+.4f m  %s  %s\n", contacts[i].h, rows[i].active ? "        " : "[weak dh]",
                    contacts[i].pair_key.c_str());
        witnesses.push_back(contacts[i].point_world);
    }
    std::printf("close the window to exit\n");
    mora::ShowEnvAndContacts(env, witnesses, 0.01f);
    return 0;
}
