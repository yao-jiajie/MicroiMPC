#include <microi_mpc/collision/scene_loader.h>
#include <iostream>
#include <random>
#include <stdexcept>

using namespace microi_mpc;
int main(int argc,char** argv)
{
    try
    {
        if(argc!=2)throw std::runtime_error("usage: kinematics_pose_checks SCENE_DIRECTORY");
        collision::SceneLoaderOptions options;options.load_flange_tools=false;
        auto loaded=collision::SceneLoader::load(argv[1],0,options);
        if(!loaded)throw std::runtime_error(loaded.message);
        auto robot=loaded.value.robot;const auto limits=robot->GetJointLimits();
        if(robot->GetDOF()!=6)throw std::runtime_error("C12A fixture needs six axes");
        std::mt19937_64 rng(9301);std::uniform_real_distribution<double> uniform(0,1);
        double pose_error=0;
        mora::VectorOfSE3 direct,placed,external;
        for(int sample=0;sample<500;++sample)
        {
            mora::JointArray q(6);for(int j=0;j<6;++j)q[j]=limits.first[j]+(limits.second[j]-limits.first[j])*uniform(rng);
            direct.clear();placed.clear();external.clear();
            robot->ComputeLinkPose(q,&direct);robot->SetJointPosition(q,placed,external);
            if(direct.size()!=7 || placed.size()!=7)throw std::runtime_error("MORA pose inventory mismatch");
            for(int b=0;b<=6;++b)pose_error=std::max(pose_error,(direct[b].matrix()-placed[b].matrix()).cwiseAbs().maxCoeff());
        }
        if(pose_error!=0)throw std::runtime_error("serial geometry invariant check failed");
        std::cout<<"500 poses: direct/placed MORA link frames agree exactly\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
