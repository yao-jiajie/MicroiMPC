/*
 * microi_mpc - Reference window for the MPC
 */

#pragma once

#include <vector>

#include "microi_mpc/types.h"

namespace microi_mpc::reference
{

    /// The window of command-space frames the MPC aims its knots at, in
    /// command radians.
    ///
    /// Regulate has no timed reference: the whole window is one rest setpoint
    /// replicated across the horizon, filled with setSetpoint() (which reuses
    /// its storage, so the fast layer does not allocate once configured).
    /// Offline demos and tests may instead load a real trajectory and walk it
    /// with setReference().
    ///
    /// There is no thread-safety here and none is wanted: the window belongs
    /// to the fast layer; no supervisor thread swaps it (see docs/threads.md).
    class ReferenceBuffer
    {
       public:
        ReferenceBuffer() = default;

        /// Replace the window with a trajectory (offline demos / tests).
        void setReference(std::vector<JointPosition> reference_rad);

        /// Regulate: replicate one rest setpoint across the whole window.
        /// The solver reads index 0; storage is reused across calls.
        void setSetpoint(const JointPosition& setpoint_rad, size_t window_size);

        /// Read frame at absolute index. Returns false if out of range.
        [[nodiscard]] bool get(size_t index, JointPosition& out) const noexcept;

        /// Current window size.
        [[nodiscard]] size_t size() const noexcept;

        /// Whether the window is empty.
        [[nodiscard]] bool empty() const noexcept;

       private:
        std::vector<JointPosition> window_;
    };

}  // namespace microi_mpc::reference
