#include "self_motion_certificate.h"
#include "environment_motion_certificate.h"
#include <Eigen/Geometry>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

using microi_mpc::experiment::SelfMotionCertificate;
namespace
{
    void require(bool value) { if (!value) throw std::runtime_error("self motion bound check failed"); }
    struct Sphere { Eigen::Vector3d center;double radius; };
    struct Witness { int link_a,link_b;double distance; };
    using Spheres=std::array<std::vector<Sphere>,7>;
    double pairDistance(const SelfMotionCertificate::Frames& frames,const Spheres& spheres,int a,int b)
    {
        double result = INFINITY;
        for(const auto& x:spheres[a])for(const auto& y:spheres[b])
            result=std::min(result,(frames[a].block<3,3>(0,0)*x.center+frames[a].block<3,1>(0,3)-
                                   frames[b].block<3,3>(0,0)*y.center-frames[b].block<3,1>(0,3)).norm()-x.radius-y.radius);
        return result;
    }
}
int main()
{
    SelfMotionCertificate::Frames frames;
    for(auto& frame:frames)frame=Eigen::Matrix4d::Identity();
    SelfMotionCertificate::Bodies bodies;
    SelfMotionCertificate cache;
    require(!cache.lower(frames,bodies));
    std::vector<Witness> witnesses{{1,2,.06}};
    require(cache.remember(frames,witnesses,.001));
    require(std::abs(*cache.lower(frames,bodies)-(.059-3e-9))<1e-15);
    auto moved=frames;
    moved[1](0,3)=.01;moved[2](0,3)=-.01;
    require(std::abs(*cache.lower(moved,bodies)-(.039-3e-9))<1e-15);
    moved[0](0,3)=1e-15;require(!cache.lower(moved,bodies));moved[0]=frames[0];
    moved[1](0,0)=std::numeric_limits<double>::quiet_NaN();require(!cache.lower(moved,bodies));
    require(!cache.remember(frames,std::vector<Witness>{},.001));require(!cache.lower(frames,bodies));
    witnesses[0].link_a=7;require(!cache.remember(frames,witnesses,.001));

    std::mt19937_64 random(84291);
    std::uniform_real_distribution<double> position(-.45,.45),delta(-.015,.015),local(-.05,.05),angle(-2,2);
    Spheres spheres;
    for(int link=0;link<7;++link)
    {
        bodies[link].center={.02,-.03,.01};
        for(int i=0;i<4;++i)
        {
            const Eigen::Vector3d center(local(random),local(random),local(random));
            spheres[link].push_back({center,.005+.001*i});
            bodies[link].radius=std::max(bodies[link].radius,(center-bodies[link].center).norm());
        }
        bodies[link].radius+=1e-12;
    }
    std::size_t positive = 0, negative = 0;
    const Eigen::Vector3d field_gradient(.4,-.7,.3);
    microi_mpc::experiment::EnvironmentMotionCertificate environment;
    for (int trial = 0; trial < 10000; ++trial)
    {
        for(int link=1;link<7;++link)
        {
            frames[link]=Eigen::Matrix4d::Identity();
            frames[link].block<3,3>(0,0)=Eigen::AngleAxisd(angle(random),Eigen::Vector3d::UnitY()).toRotationMatrix();
            for(int d=0;d<3;++d)frames[link](d,3)=position(random);
            moved[link]=frames[link];
            const double turn=trial%10==0 ? angle(random) : delta(random);
            moved[link].block<3,3>(0,0)=Eigen::AngleAxisd(turn,Eigen::Vector3d::UnitZ()).toRotationMatrix()*
                                       frames[link].block<3,3>(0,0);
            for(int d=0;d<3;++d)moved[link](d,3)+=delta(random);
        }
        moved[0]=frames[0];
        witnesses.clear();
        double exact=INFINITY;
        for(int a=0;a<7;++a)for(int b=a+1;b<7 && witnesses.size()<12;++b)
        {
            witnesses.push_back({a,b,pairDistance(frames,spheres,a,b)-1e-5});
            exact=std::min(exact,pairDistance(moved,spheres,a,b)-.001);
        }
        require(cache.remember(frames,witnesses,.001));
        const auto bound=cache.lower(moved,bodies);
        require(bound.has_value());
        require(*bound<=exact-1e-5+1e-14);
        if(*bound>1e-6){++positive;require(exact>0);}else ++negative;
        // A hit cannot alter the anchor. Exercise small nonorthogonality too:
        // the Frobenius bound does not assume ideal rotation matrices.
        require(*cache.lower(moved,bodies)==*bound);
        std::array<double,7> environment_h{};
        for(int link=1;link<7;++link)
        {
            environment_h[link]=INFINITY;
            for(const auto& sphere:spheres[link])
            {
                const auto world=(frames[link].block<3,3>(0,0)*sphere.center+frames[link].block<3,1>(0,3)).eval();
                environment_h[link]=std::min(environment_h[link],field_gradient.dot(world)+.3-sphere.radius-.03);
            }
        }
        environment.remember(frames,environment_h,.03);
        const double current_safe=trial%2 ? .02 : .03;
        const auto field_bound=environment.lower(moved,bodies,field_gradient.norm(),current_safe,1e-9);
        require(field_bound.has_value());
        for(int link=1;link<7;++link)
            for(const auto& sphere:spheres[link])
            {
                const auto world=(moved[link].block<3,3>(0,0)*sphere.center+moved[link].block<3,1>(0,3)).eval();
                require((*field_bound)[link]<=field_gradient.dot(world)+.3-sphere.radius-current_safe+1e-14);
            }
        if(trial%10==0)
        {
            moved[3](0,1)+=.02;
            const auto extra=cache.lower(moved,bodies);
            require(extra.has_value());
            for(const auto& pair:witnesses)
            {
                require(*extra<=pairDistance(moved,spheres,pair.link_a,pair.link_b)-.001-1e-5+1e-14);
            }
        }
    }
    require(positive && negative);
    std::cout << "10000 rigid-body self-pair and environment field comparisons passed; positive=" << positive
              << " uncertain=" << negative << '\n';
}
