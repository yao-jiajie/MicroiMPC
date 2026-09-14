/*
 * microi_mpc - Reference window for the MPC
 */

#pragma once

#include <memory>
#include <vector>

#include "microi_mpc/reference/nominal_reference.h"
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

        /// Track: replace the window with a timed state sequence. The
        /// position window is filled from the same samples, so consumers that
        /// only read positions keep working. setSetpoint() / setReference()
        /// clear the states again.
        void setStateReference(std::vector<NominalState> states);

        /// Track: install a state sequence already owned elsewhere (the
        /// runtime's reference mailbox). No sample copy; the position window
        /// still reuses its own storage.
        void setStateReference(std::shared_ptr<const std::vector<NominalState>> states);

        /// Read frame at absolute index. Returns false if out of range.
        [[nodiscard]] bool get(size_t index, JointPosition& out) const noexcept;

        /// Read the full state at absolute index. False when the buffer holds
        /// positions only or the index is out of range.
        [[nodiscard]] bool getState(size_t index, NominalState& out) const noexcept;

        /// Whether the last setter installed a state sequence.
        [[nodiscard]] bool hasStateReference() const noexcept
        {
            return state_window_ != nullptr && !state_window_->empty();
        }

        /// Current window size.
        [[nodiscard]] size_t size() const noexcept;

        /// Whether the window is empty.
        [[nodiscard]] bool empty() const noexcept;

       private:
        void rebuildPositionWindow();

        std::vector<JointPosition> window_;
        std::shared_ptr<const std::vector<NominalState>> state_window_;
    };

}  // namespace microi_mpc::reference
