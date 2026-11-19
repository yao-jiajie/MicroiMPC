#pragma once

#include <mora/robot/robot.h>
#include <array>
#include <stdexcept>

namespace microi_mpc::experiment
{
    inline Eigen::Matrix<double,1,6> relativeSelfGradient(const Eigen::Vector3d& normal,
        const Eigen::Vector3d& center_b,const mora::Jacobian& jacobian,int link_a,int link_b)
    {
        Eigen::Matrix<double,1,6> gradient=Eigen::Matrix<double,1,6>::Zero();
        const Eigen::Vector3d moment=center_b.cross(normal);
        // A common upstream rigid motion preserves the sphere-pair distance.
        // Only joints after body A and up to body B can change it.
        for(int j=link_a;j<link_b;++j)
            gradient[j]=-normal.dot(jacobian.block<3,1>(3,j))-moment.dot(jacobian.block<3,1>(0,j));
        return gradient;
    }
    // Private to the validated identity-frame, rigid C12A/C12B six-joint chains.
    // MORA still computes all current link poses and supplies the calibration
    // Jacobian. A joint screw expressed in its own rigid child frame is fixed.
    class PoseJacobian
    {
       public:
        void calibrate(const std::array<mora::SE3,7>& poses, const mora::Jacobian& world)
        {
            if (world.rows()!=6 || world.cols()!=6 || !world.allFinite())
                throw std::runtime_error("invalid MORA pose-Jacobian calibration");
            for (int j=0;j<6;++j)
            {
                const auto& p=poses[j+1];
                const Eigen::Vector3d w=world.block<3,1>(0,j), v=world.block<3,1>(3,j);
                local_.block<3,1>(0,j)=p.rotation().transpose()*w;
                local_.block<3,1>(3,j)=p.rotation().transpose()*(v-p.translation().cross(w));
            }
            ready_=true;
        }
        bool ready() const noexcept { return ready_; }
        void evaluate(const std::array<mora::SE3,7>& poses, mora::Jacobian& world) const
        {
            if (!ready_) throw std::runtime_error("uncalibrated pose Jacobian");
            world.resize(6,6);
            for (int j=0;j<6;++j)
            {
                const auto& p=poses[j+1];
                const Eigen::Vector3d w=p.rotation()*local_.block<3,1>(0,j);
                world.block<3,1>(0,j)=w;
                world.block<3,1>(3,j)=p.rotation()*local_.block<3,1>(3,j)+p.translation().cross(w);
            }
            if (!world.allFinite()) throw std::runtime_error("nonfinite pose Jacobian");
        }
       private:
        bool ready_=false;
        Eigen::Matrix<double,6,6> local_;
    };
}
