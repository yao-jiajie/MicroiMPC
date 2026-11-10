#include "pose_jacobian.h"
#include "sphere_centers.h"
#include <microi_mpc/collision/scene_loader.h>
#include <iostream>
#include <random>

using namespace microi_mpc;
int main(int argc,char** argv)
{
    try
    {
        if(argc!=2) throw std::runtime_error("usage: pose_jacobian_checks SCENE_DIRECTORY");
        collision::SceneLoaderOptions options;options.load_flange_tools=false;
        auto loaded=collision::SceneLoader::load(argv[1],0,options);
        if(!loaded) throw std::runtime_error(loaded.message);
        auto robot=loaded.value.robot;
        const auto limits=robot->GetJointLimits();
        const mora::Vector3 zero=mora::Vector3::Zero();
        std::mt19937_64 rng(81011);std::uniform_real_distribution<double> uniform(0,1);
        experiment::PoseJacobian model;
        double matrix_error=0,point_error=0,center_error=0,self_error=0;
        for(int sample=0;sample<500;++sample)
        {
            mora::JointArray q(6);
            for(int j=0;j<6;++j) q[j]=limits.first[j]+(limits.second[j]-limits.first[j])*uniform(rng);
            mora::VectorOfSE3 source;robot->ComputeLinkPose(q,&source);
            if(source.size()!=7) throw std::runtime_error("pose inventory mismatch");
            std::array<mora::SE3,7> poses;std::copy(source.begin(),source.end(),poses.begin());
            if(sample==0) model.calibrate(poses,robot->ComputeJacobian(q,6,&zero));
            mora::Jacobian full;model.evaluate(poses,full);
            experiment::SphereCenters spheres;
            std::array<std::vector<std::int64_t>,7> ids;
            std::array<std::vector<method05::Point>,7> groups;
            std::vector<Eigen::Vector3d> world,expected_centers;
            std::vector<method05::Point> points;
            for(int link=1;link<=6;++link)
                for(int k=0;k<1+sample%17;++k)
                {
                    const Eigen::Vector3d p{uniform(rng)*.2,uniform(rng)*.2,uniform(rng)*.2};
                    ids[link].push_back(expected_centers.size());groups[link].push_back({});
                    spheres.add(link,p);expected_centers.push_back(poses[link]*p);
                }
            world.resize(expected_centers.size());points.resize(world.size());
            if(spheres.evaluate(poses,ids,world,points,groups,{-4,-4,-4},{4,4,4}))
                throw std::runtime_error("vector centers rejected an in-domain point");
            for(std::size_t k=0;k<world.size();++k)
                center_error=std::max(center_error,(world[k]-expected_centers[k]).cwiseAbs().maxCoeff());
            if(!spheres.evaluate(poses,ids,world,points,groups,{8,8,8},{9,9,9}))
                throw std::runtime_error("vector centers accepted an out-of-domain point");
            for(int a=0;a<6;++a)for(int b=a+1;b<=6;++b)
            {
                const Eigen::Vector3d ca=poses[a]*Eigen::Vector3d(.03,.01,.05),cb=poses[b]*Eigen::Vector3d(.02,-.04,.01);
                const Eigen::Vector3d normal=(ca-cb).normalized();
                const auto reduced=experiment::relativeSelfGradient(normal,cb,full,a,b);
                const mora::Jacobian ja=a ? robot->ComputeJacobian(q,a,&zero) : mora::Jacobian::Zero(6,6);
                const auto jb=robot->ComputeJacobian(q,b,&zero);
                for(int j=0;j<6;++j)
                {
                    const double expected=normal.dot(ja.block<3,1>(3,j)+ja.block<3,1>(0,j).cross(ca))-
                        normal.dot(jb.block<3,1>(3,j)+jb.block<3,1>(0,j).cross(cb));
                    self_error=std::max(self_error,std::abs(expected-reduced[j]));
                }
            }
            for(int link=1;link<=6;++link)
            {
                mora::Jacobian actual=mora::Jacobian::Zero(6,6);actual.leftCols(link)=full.leftCols(link);
                const auto expected=robot->ComputeJacobian(q,link,&zero);
                matrix_error=std::max(matrix_error,(actual-expected).cwiseAbs().maxCoeff());
                const mora::Vector3 local{.1*(uniform(rng)-.5),.1*(uniform(rng)-.5),.1*(uniform(rng)-.5)};
                const mora::Vector3 world=poses[link]*local;
                for(int j=0;j<6;++j)
                {
                    auto plus=q,minus=q;plus[j]+=1e-6;minus[j]-=1e-6;
                    const mora::Vector3 fd=(robot->ComputeFK(plus,link)*local-robot->ComputeFK(minus,link)*local)/2e-6;
                    const mora::Vector3 analytic=actual.block<3,1>(3,j)+actual.block<3,1>(0,j).cross(world);
                    point_error=std::max(point_error,(fd-analytic).cwiseAbs().maxCoeff());
                }
            }
        }
        if(matrix_error>1e-11 || point_error>1e-7 || center_error!=0 || self_error>1e-11)
            throw std::runtime_error("pose Jacobian/vector-center SDK mismatch");
        std::cout<<"500 poses, 3000 SDK matrices, 18000 point derivatives; matrix/derivative/center errors: "
                 <<matrix_error<<", "<<point_error<<", "<<center_error<<", relative self "<<self_error<<'\n';
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
