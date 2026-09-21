#include "microi_mpc/reference/reference_buffer.h"

#include <utility>

namespace microi_mpc::reference
{

    void ReferenceBuffer::setReference(std::vector<JointPosition> reference_rad)
    {
        window_ = std::move(reference_rad);
        state_window_.reset();
    }

    void ReferenceBuffer::setSetpoint(const JointPosition& setpoint_rad, size_t window_size)
    {
        window_.assign(window_size, setpoint_rad);
        state_window_.reset();
    }

    void ReferenceBuffer::setStateReference(std::vector<NominalState> states)
    {
        setStateReference(std::make_shared<const std::vector<NominalState>>(std::move(states)));
    }

    void ReferenceBuffer::setStateReference(std::shared_ptr<const std::vector<NominalState>> states)
    {
        state_window_ = std::move(states);
        window_.clear();
    }

    bool ReferenceBuffer::get(size_t index, JointPosition& out) const noexcept
    {
        if (index >= size())
        {
            return false;
        }
        out = state_window_ != nullptr ? (*state_window_)[index].position : window_[index];
        return true;
    }

    bool ReferenceBuffer::getState(size_t index, NominalState& out) const noexcept
    {
        if (state_window_ == nullptr || index >= state_window_->size())
        {
            return false;
        }
        out = (*state_window_)[index];
        return true;
    }

    size_t ReferenceBuffer::size() const noexcept
    {
        return state_window_ != nullptr ? state_window_->size() : window_.size();
    }

    bool ReferenceBuffer::empty() const noexcept { return size() == 0; }

}  // namespace microi_mpc::reference
