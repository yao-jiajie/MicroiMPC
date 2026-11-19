// Exercise timed replay against the SDK's actual robot-placement callbacks,
// without opening or realizing a graphics window.
#define main scene_viz_main
#include "../../example/scene_viz.cpp"
#undef main
#include <stdexcept>

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

int main()
{
    try
    {
        SceneLoader::Options options;
        options.load_flange_tools = false;
        auto scene = SceneLoader::load("assets/machine_2042522135246671872", 0, options);
        require(scene.ok(), "load scene");
        const JointPosition start{1.61787, .588721, -1.46917, 2.68441, 1.54869, -1.59173};
        std::vector<JointPosition> actual(9, start);
        for (size_t i = 0; i < actual.size(); ++i) actual[i][0] += .001 * i;
        const std::vector<JointPosition> reference{actual[0], actual[4], actual[8]};
        mora::PathVisualizationConfig config(scene.value.env);
        config.SetMultiRobotPaths(mora::VectorOfMatrix{makeTrace(reference, 6), makeTrace(actual, 6)})
              .DisableDownsample().HideHud();
        mora::PathVisualizationBuilder builder(config);
        auto root = builder.BuildScene();
        auto cursor = std::make_shared<PlaybackCursor>();
        const std::vector<osg::ref_ptr<osg::Group>> lines{
            makePathLine(scene.value.robot, reference, 0, true),
            makePathLine(scene.value.robot, actual, 1, true)};
        installPathLines(builder, *root, lines, cursor);
        osg::ref_ptr<PathPlaybackHandler> player =
            new PathPlaybackHandler(builder.GetHandler(), cursor, {.016, .004}, 1.0);
        osgViewer::Viewer viewer;
        const auto event = [&](osgGA::GUIEventAdapter::EventType type, double time, int key = 0)
        {
            osg::ref_ptr<osgGA::GUIEventAdapter> input = new osgGA::GUIEventAdapter;
            input->setEventType(type);
            input->setTime(time);
            input->setKey(key);
            if (!player->handle(*input, viewer)) builder.GetHandler()->handle(*input, viewer);
        };
        const auto poseIs = [&](const JointPosition& q)
        {
            require((scene.value.robot->GetCurrentJointPosition() - toMoraJoints(q, 6)).norm() < 1e-12,
                    "robot placement differs from selected timed sample");
        };
        event(osgGA::GUIEventAdapter::FRAME, 10);
        event(osgGA::GUIEventAdapter::FRAME, 10.016);
        require(cursor->path == 0 && cursor->point == 1, "reference uses 16 ms samples");
        poseIs(reference[1]);
        event(osgGA::GUIEventAdapter::KEYDOWN, 10.017, osgGA::GUIEventAdapter::KEY_Up);
        event(osgGA::GUIEventAdapter::FRAME, 10.026);
        event(osgGA::GUIEventAdapter::FRAME, 10.034);
        require(cursor->path == 1 && cursor->point == 2, "actual uses 4 ms samples after switching");
        poseIs(actual[2]);
        require(lines[0]->getNodeMask() == 0 && lines[1]->getNodeMask() != 0, "only actual trace visible");
        event(osgGA::GUIEventAdapter::KEYDOWN, 10.035, osgGA::GUIEventAdapter::KEY_Space);
        event(osgGA::GUIEventAdapter::FRAME, 11);
        poseIs(actual[2]);
        require(!player->playing(), "space pauses");
        event(osgGA::GUIEventAdapter::KEYDOWN, 12, osgGA::GUIEventAdapter::KEY_Space);
        event(osgGA::GUIEventAdapter::FRAME, 12);
        event(osgGA::GUIEventAdapter::FRAME, 12.024);
        poseIs(actual.back());
        require(!player->playing() && cursor->point == 8, "playback stops on final sample");
        event(osgGA::GUIEventAdapter::KEYDOWN, 13, osgGA::GUIEventAdapter::KEY_Left);
        event(osgGA::GUIEventAdapter::FRAME, 14);
        poseIs(actual[7]);
        require(!player->playing(), "manual stepping stays paused");
        event(osgGA::GUIEventAdapter::KEYDOWN, 15, 'r');
        event(osgGA::GUIEventAdapter::FRAME, 15);
        poseIs(actual[0]);
        event(osgGA::GUIEventAdapter::FRAME, 16);
        poseIs(actual.back());
        event(osgGA::GUIEventAdapter::KEYDOWN, 17, osgGA::GUIEventAdapter::KEY_Down);
        require(cursor->path == 0 && cursor->point == 0, "two paths only, down selects complete reference");
        require(player->playing(), "switching path starts continuous playback even after the previous end");
        require(lines[0]->getNodeMask() != 0 && lines[1]->getNodeMask() == 0, "only reference trace visible");
        for (const auto& trace : builder.GetHandler()->GetTrace())
            if (trace)
            {
                require(trace->getNodeMask() == 0, "native duplicate traces stay hidden");
                require(trace->getNumParents() == 0, "native duplicate traces stay detached after switching");
            }
        std::cout << "Timed replay passed: reference/actual periods, selection, pause/resume, end, restart and stepping.\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
