#include "microi_mpc/reference/reference_buffer.h"

#include <utility>

namespace microi_mpc::reference
{

    void ReferenceBuffer::setReference(std::vector<JointPosition> reference_rad) { window_ = std::move(reference_rad); }

    void ReferenceBuffer::setSetpoint(const JointPosition& setpoint_rad, size_t window_size)
    {
        window_.assign(window_size, setpoint_rad);
    }

    bool ReferenceBuffer::get(size_t index, JointPosition& out) const noexcept
    {
        if (index >= window_.size())
        {
            return false;
        }
        out = window_[index];
        return true;
    }

    size_t ReferenceBuffer::size() const noexcept { return window_.size(); }

    bool ReferenceBuffer::empty() const noexcept { return window_.empty(); }

}  // namespace microi_mpc::reference
