#pragma once
#include <array>
#include <cstddef>

namespace microi_mpc::experiment
{
    // Private diagnostic ABI. No allocation or solver-state mutation in record().
    struct MeritEvent
    {
        int phase=0,iteration=0,native_status=0,native_iterations=0;
        double before=0,model=0,after=0,predicted_gain=0,actual_gain=0;
        double anchor_cost=0,cost=0,anchor_h=0,h=0,model_h=0;
        double anchor_box=0,box=0,step=0,trust=0;
        double geometry_tolerance=0,step_tolerance=0,cost_allowance=0,restoration_fraction=0;
        bool geometry_feasible=false,ordinary=false,small_step=false,restoration=false,merit_pass=false;
        bool feasibility_only=false,projected=false,native_converged=false,correction_pending=false;
    };
    struct MeritCycle
    {
        std::array<MeritEvent,64> events{};
        std::size_t count=0,dropped=0;
    };
    void resetMeritObserver() noexcept;
    const MeritCycle& meritObserverSnapshot() noexcept;
    void recordMeritEvent(const MeritEvent&) noexcept;
}
