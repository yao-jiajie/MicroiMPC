// Generate a dynamic-obstacle frame stream CSV for scene_viz --dynamic.
//
// Picks a static device from the cell, loads the scene with it marked
// dynamic, and writes a 5 Hz stream where the device shuttles between its
// loaded pose and a pose pushed +1 m in X. Frames reference the device's
// ObjectGroup name ("obs/<device_id>"), which is what the tracked loader
// and the runtime registry both key on.
//
//   cmake --build build -j$(nproc) --target microi_mpc_shared
//   g++ -O2 -std=c++17 -Iinclude -I/usr/include/eigen3 \
//       tools/probe_dynamic_frames.cpp -Lbuild -lmicroi_mpc \
//       -Wl,-rpath,$PWD/build -o build/probe_dynamic_frames
//   ./build/probe_dynamic_frames [scene_dir] [frames] > /tmp/dynamic.csv
//   ./build/example/microi_mpc_scene_viz <scene_dir> --dynamic /tmp/dynamic.csv
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "microi_mpc/collision/scene_loader.h"
#include "microi_mpc/constants.h"

using microi_mpc::collision::SceneLoader;
using microi_mpc::collision::SceneLoaderOptions;

int main(int argc, char **argv)
{
    const std::string scene = (argc > 1 && argv[1][0] != '\0') ? argv[1] : SceneLoader::resolveSceneDir();
    const int frames = argc > 2 ? std::atoi(argv[2]) : 100;

    const auto manifest = SceneLoader::inspect(scene);
    if (!manifest)
    {
        std::fprintf(stderr, "inspect failed: %s\n", manifest.message.c_str());
        return 1;
    }
    std::string device;
    for (const auto &d : manifest.value.devices)
    {
        if (d.role == "static" && d.id != microi_mpc::constants::kC12aMachineTableDeviceId)
        {
            device = d.id;
            break;
        }
    }
    if (device.empty())
    {
        std::fprintf(stderr, "no movable static device in this cell\n");
        return 1;
    }

    SceneLoaderOptions opt;
    opt.dynamic_device_ids = {device};
    auto loaded = SceneLoader::load(scene, 0u, opt);
    if (!loaded)
    {
        std::fprintf(stderr, "load failed: %s\n", loaded.message.c_str());
        return 1;
    }
    const auto &group = loaded.value.dynamic_devices.at(device);
    const mora::SE3 base = group->GetTransform();

    const std::string name = "obs/" + device;
    const double period = 0.2;  // 5 Hz
    std::printf("# sequence,time_s,object_name,m00,m01,...,m33\n");
    for (int i = 0; i < frames; ++i)
    {
        const double t = static_cast<double>(i) * period;
        const double k = 0.5 * (1.0 - std::cos(2.0 * M_PI * static_cast<double>(i) / 20.0));  // shuttle
        mora::SE3 tf = base;
        tf(0, 3) += 1.0 * k;
        std::printf("%llu,%.3f,%s", static_cast<unsigned long long>(i + 1), t, name.c_str());
        for (int r = 0; r < 4; ++r)
        {
            for (int c = 0; c < 4; ++c)
            {
                std::printf(",%.9g", tf(r, c));
            }
        }
        std::printf("\n");
    }
    std::fprintf(stderr, "wrote %d frames for %s\n", frames, name.c_str());
    return 0;
}
