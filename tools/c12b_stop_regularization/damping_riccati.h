#pragma once
#ifndef EIGEN_MPL2_ONLY
#define EIGEN_MPL2_ONLY
#endif
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <vector>

namespace microi_mpc::experiment
{
    // Scalar-input LQR with the complete stage state/input cross term.
    // Cached curvature is independent of the reference/free-response gradient.
    class DampingLqrCurvature
    {
        using M=Eigen::Matrix3d;
        using V=Eigen::Vector3d;
        using Row=Eigen::RowVector3d;
        struct Stage {Row cross,gain;double denominator=0;};
        M a_;
        V b_;
        std::vector<Stage> stages_;
        std::vector<double> affine_;
        bool valid_=false;
      public:
        template<class StateCost,class InputCost,class CrossCost>
        void initialize(int count,const M& a,const V& b,StateCost state_cost,InputCost input_cost,CrossCost cross_cost)
        {
            a_=a;b_=b;valid_=false;stages_.resize(count);affine_.resize(count);
            M p=state_cost(count);
            for(int k=count-1;k>=0;--k)
            {
                auto& s=stages_[k];
                s.denominator=input_cost(k)+b.dot(p*b);
                if(!std::isfinite(s.denominator) || s.denominator<=0)return;
                s.cross=cross_cost(k)+b.transpose()*p*a;
                s.gain=-s.cross/s.denominator;
                p=(state_cost(k)+a.transpose()*p*a-s.cross.transpose()*s.cross/s.denominator).eval();
                p=(.5*(p+p.transpose())).eval();
                if(!p.allFinite())return;
            }
            valid_=true;
        }
        template<class StateLinear,class InputLinear,class Publish>
        bool solve(StateLinear state_linear,InputLinear input_linear,Publish publish,bool& clipped,bool bound_inputs=true)
        {
            if(!valid_)return false;
            const int count=int(stages_.size());V linear=state_linear(count);
            for(int k=count-1;k>=0;--k)
            {
                const auto& s=stages_[k];const double rhs=input_linear(k)+b_.dot(linear);
                affine_[k]=-rhs/s.denominator;
                linear=(state_linear(k)+a_.transpose()*linear-s.cross.transpose()*(rhs/s.denominator)).eval();
            }
            V x=V::Zero();
            for(int k=0;k<count;++k)
            {
                const double raw=stages_[k].gain.dot(x)+affine_[k];if(!std::isfinite(raw))return false;
                const double u=bound_inputs?std::clamp(raw,-1.,1.):raw;
                clipped|=bound_inputs && std::abs(raw)>1;publish(k,u);x=(a_*x+b_*u).eval();
            }
            return true;
        }
    };
}
