#pragma once
#ifndef EIGEN_MPL2_ONLY
#define EIGEN_MPL2_ONLY
#endif
#include <Eigen/Core>
#include <array>
#include <algorithm>
#include <cmath>
#include <optional>

namespace microi_mpc::experiment
{
    // Pointwise bounds for an immutable sphere inventory and enabled pair set.
    // Each body ball encloses local sphere CENTERS, not their surface union;
    // radii are constant and cancel from the displacement inequality.
    class SelfMotionCertificate
    {
       public:
        static constexpr double kArithmeticReserveM = 1e-9;
        struct Body
        {
            Eigen::Vector3d center = Eigen::Vector3d::Zero();
            double radius = 0;
        };
        using Bodies = std::array<Body,7>;
        using Frames = std::array<Eigen::Matrix4d,7>;
        template<class PoseFrames>
        static std::optional<std::array<double,7>> displacements(const PoseFrames& frames,
                                                                const Frames& old_frames,const Bodies& bodies)
        {
            if(!frames[0].matrix().allFinite() ||
               !(frames[0].matrix().array()==old_frames[0].array()).all())return std::nullopt;
            std::array<double,7> delta{};
            for(int link=1;link<7;++link)
            {
                const auto& current=frames[link].matrix();
                const auto& old=old_frames[link];
                const auto& body=bodies[link];
                if(!current.allFinite() || !body.center.allFinite() ||
                   !std::isfinite(body.radius) || body.radius<0)return std::nullopt;
                const Eigen::Matrix3d rotation=current.template block<3,3>(0,0)-old.template block<3,3>(0,0);
                const Eigen::Vector3d translation=current.template block<3,1>(0,3)-old.template block<3,1>(0,3);
                delta[link]=(rotation*body.center+translation).norm()+rotation.norm()*body.radius+
                            kArithmeticReserveM;
            }
            return delta;
        }
        template<class PoseFrames, class Witnesses>
        bool remember(const PoseFrames& frames, const Witnesses& witnesses, double safe)
        {
            valid_ = false;
            if (witnesses.empty() || witnesses.size()>pairs_.size() || !std::isfinite(safe)) return false;
            for(int link=0;link<7;++link)
            {
                if(!frames[link].matrix().allFinite())return false;
                frames_[link]=frames[link].matrix();
            }
            count_=witnesses.size();
            for(std::size_t i=0;i<count_;++i)
            {
                const auto& w=witnesses[i];
                if(w.link_a<0 || w.link_b<0 || w.link_a>=7 || w.link_b>=7 ||
                   w.link_a==w.link_b || !std::isfinite(w.distance))return false;
                pairs_[i]={w.link_a,w.link_b,w.distance-safe};
            }
            valid_ = true;
            return true;
        }
        template<class PoseFrames>
        std::optional<double> lower(const PoseFrames& frames,const Bodies& bodies) const
        {
            // The caller checks every current sphere's audited domain. Base
            // spheres are fixed: their transform must match exactly.
            if(!valid_)return std::nullopt;
            const auto delta=displacements(frames,frames_,bodies);
            if(!delta)return std::nullopt;
            double result=INFINITY;
            for(std::size_t i=0;i<count_;++i)
                result=std::min(result,pairs_[i].h-(*delta)[pairs_[i].a]-(*delta)[pairs_[i].b]-kArithmeticReserveM);
            // Stored h includes the original SHUA allowance; this additional
            // reserve is engineering arithmetic, not an interval certificate.
            // A hit never moves the anchor, avoiding chained estimates.
            return std::isfinite(result) ? std::optional<double>(result) : std::nullopt;
        }

       private:
        struct Pair { int a=0,b=0;double h=0; };
        Frames frames_;
        std::array<Pair,21> pairs_;
        std::size_t count_=0;
        bool valid_ = false;
    };
}
