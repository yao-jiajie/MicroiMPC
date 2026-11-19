#pragma once
#include <array>
#include <vector>
#include <cstdint>
#include <cmath>
#include <shua/core.h>
namespace microi_mpc::experiment
{
    struct RigidFrame { std::array<double,9> r{1,0,0,0,1,0,0,0,1}; std::array<double,3> t{}; };
    struct SelfSphereBounds
    {
        struct Ball { std::array<double,3> center{}; double radius=0; int body=-1; };
        const void* model=nullptr;
        std::vector<Ball> local,world;
        std::vector<std::array<int,2>> seeds;
        bool tight=false;
        bool near_first=false;
        bool lazy_world=false;
        std::array<std::uint64_t,7> frame_epochs{};
        std::vector<std::uint64_t> node_epochs;
        std::uint64_t world_node_updates=0;
        std::array<RigidFrame,7> previous_frames;
        std::array<bool,7> frame_ready{};
        std::uint64_t checks=0,node_tests=0;
        void query(void*,const std::vector<float>&,const std::array<RigidFrame,7>&,
                   std::vector<shua_result_v1>&,bool groups, float distance_cap = INFINITY);
    };
}
