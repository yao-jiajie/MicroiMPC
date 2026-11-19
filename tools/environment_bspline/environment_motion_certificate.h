#pragma once
#include "self_motion_certificate.h"

namespace microi_mpc::experiment
{
    // A pointwise field lower bound for each immutable link sphere inventory.
    // The caller supplies the audited global B-spline gradient bound, checks
    // every current center's field domain, and queries uncertain links fresh.
    class EnvironmentMotionCertificate
    {
       public:
        template<class PoseFrames>
        void remember(const PoseFrames& frames,const std::array<double,7>& h,double safe)
        {
            valid_=false;
            if(!std::isfinite(safe))return;
            for(int link=0;link<7;++link)
            {
                if(!frames[link].matrix().allFinite() || (link && !std::isfinite(h[link])))return;
                frames_[link]=frames[link].matrix();
            }
            h_=h;safe_=safe;valid_=true;
        }
        template<class PoseFrames>
        std::optional<std::array<double,7>> lower(const PoseFrames& frames,
                                                 const SelfMotionCertificate::Bodies& bodies,
                                                 double gradient_bound,double safe,double guard) const
        {
            if(!valid_ || !std::isfinite(gradient_bound) || gradient_bound<0 ||
               !std::isfinite(safe) || !std::isfinite(guard) || guard<0)return std::nullopt;
            const auto delta=SelfMotionCertificate::displacements(frames,frames_,bodies);
            if(!delta)return std::nullopt;
            std::array<double,7> result{};
            for(int link=1;link<7;++link)
                result[link]=h_[link]-gradient_bound*(*delta)[link]+safe_-safe-guard;
            return result;
        }

       private:
        SelfMotionCertificate::Frames frames_;
        std::array<double,7> h_{};
        double safe_=0;
        bool valid_=false;
    };
}
