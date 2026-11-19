#include "shua_group_query.h"
#include "shua_refit_policy.h"
#include "shua_bvh_builder.h"
#include "shua_rounding.h"
#include "shua_sphere_bounds.h"
#include <cstring>
#include <shua/core.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>

using namespace microi_mpc::experiment;
namespace
{
    void require(bool value,const char* message){if(!value)throw std::runtime_error(message);}
    void same(const shua_result_v1& a,const shua_result_v1& b)
    {
        require(a.checked==b.checked && a.status==b.status && a.coverage_complete==b.coverage_complete &&
                a.distance_complete==b.distance_complete && a.distance_computed==b.distance_computed,
                "minimum completeness/status mismatch");
        require(a.minimum_distance==b.minimum_distance && a.minimum_clearance==b.minimum_clearance,
                "minimum value mismatch");
        const auto& x=a.distance_witness;const auto& y=b.distance_witness;
        require(x.pair_id==y.pair_id && x.sphere_a==y.sphere_a && x.sphere_b==y.sphere_b &&
                x.body_a==y.body_a && x.body_b==y.body_b,"minimum stable witness mismatch");
    }
    float distance(const float* a,const float* b,float ra,float rb)
    {
        const float dx=a[0]-b[0],dy=a[1]-b[1],dz=a[2]-b[2];
        const float ds=(dx*dx+dy*dy)+dz*dz;
        const float d=std::sqrt(ds)-ra;
        return d-rb;
    }
}
int main()
{
    try
    {
        constexpr int bodies=7,per_body=73,count=bodies*per_body;
        std::mt19937 random(3401);
        for(int i=0;i<100000;++i)
        {
            std::uint32_t fbits=random();std::uint64_t dbits=(std::uint64_t(random())<<32)|random();
            float f;double d;std::memcpy(&f,&fbits,4);std::memcpy(&d,&dbits,8);
            if(std::isfinite(f)){const auto a=shua::detail::nextUp(f),b=std::nextafter(f,INFINITY);require(std::memcmp(&a,&b,4)==0,"FP32 next-up mismatch");}
            if(std::isfinite(d)){const auto a=shua::detail::nextUp(d),b=std::nextafter(d,std::numeric_limits<double>::infinity());require(std::memcmp(&a,&b,8)==0,"FP64 next-up mismatch");}
        }
        for(double d:{0.,-0.,std::numeric_limits<double>::denorm_min(),-std::numeric_limits<double>::denorm_min(),
                      std::numeric_limits<double>::max(),-std::numeric_limits<double>::max()})
        {const auto a=shua::detail::nextUp(d),b=std::nextafter(d,INFINITY);require(std::memcmp(&a,&b,8)==0,"FP64 boundary successor mismatch");}
        std::uniform_real_distribution<float> coordinate(-.15f,.15f),radius(.001f,.08f);
        shua::core::CollisionDescription description;description.model_id=count;
        for(int b=0;b<bodies;++b)
        {
            shua_body_v1 body{};body.id=body.link_id=b;body.node=-1;
            for(int d=0;d<4;++d)body.transform[5*d]=1;
            description.bodies.push_back(body);
            for(int i=0;i<per_body;++i)
            {
                shua_sphere_v1 sphere{};sphere.body=b;sphere.id=count-(b*per_body+i);
                sphere.radius=radius(random);
                for(auto& x:sphere.center)x=coordinate(random);
                if(i==0){std::fill_n(sphere.center,3,0.);sphere.radius=.01f;}
                if(i%2) {const auto& previous=description.spheres.back();sphere.radius=previous.radius;
                         std::copy(previous.center,previous.center+3,sphere.center);}
                description.spheres.push_back(sphere);
            }
            for(int a=0;a+1<b;++a)
            {
                shua_pair_v1 pair{};pair.id=100*a+b;pair.body_a=a;pair.body_b=b;pair.category=1;pair.map_id=-1;
                description.pairs.push_back(pair);
            }
        }
        shua::core::CompiledModel models[2];
        models[0]=shua::core::CompiledModel({},description);
        {
            shua::detail::SahBuildScope scope(true);
            models[1]=shua::core::CompiledModel({},description);
        }
        std::shared_ptr<void> contexts[6];
        for(int mode=0;mode<6;++mode)
        {
            void* pointer=nullptr;
            shua::core::Check(shua_v1_context_create(models[mode>=4?1:0].NativeHandle(),nullptr,0,1,&pointer));
            contexts[mode]={pointer,shua_v1_context_destroy};
        }
        shua_config_v1 config{};config.abi_version=1;config.struct_size=sizeof(config);
        config.calculate_collision=config.calculate_self_collision=config.calculate_distance=1;
        config.self_distance_threshold=.001;
        std::vector<float> centers(3*count);
        SelfSphereBounds rigid;
        std::array<SelfSphereBounds,4> rigid_modes;
        rigid_modes[0].tight=true;
        rigid_modes[1].tight=true;rigid_modes[1].near_first=true;
        rigid_modes[2].tight=true;rigid_modes[2].lazy_world=true;
        rigid_modes[3].tight=true;rigid_modes[3].near_first=true;rigid_modes[3].lazy_world=true;
        std::array<RigidFrame,7> frames;
        std::vector<shua_result_v1> rigid_result;
        SelfSphereBounds thresholded;
        thresholded.tight=thresholded.near_first=thresholded.lazy_world=true;
        std::size_t threshold_certificates=0;
        std::vector<shua_result_v1> grouped[6];
        std::vector<std::array<int,3>> seeds[6];
        for(int mode=0;mode<6;++mode)
        {grouped[mode].resize(description.pairs.size());seeds[mode].assign(description.pairs.size(),{-1,-1,-1});}
        for(int trial=0;trial<240;++trial)
        {
            for(int b=0;b<bodies;++b)
            {
                const double angle=.03*trial+.4*b,cs=std::cos(angle),sn=std::sin(angle);
                auto& f=frames[b];f.r={cs,-sn,0,sn,cs,0,0,0,1};
                f.t={.18*std::sin(.017*trial+b),.15*std::cos(.021*trial+b),.15*std::sin(.023*trial+2*b)};
                if(trial<2){f=RigidFrame{};if(!trial)f.t[0]=1.8-.3*b;}
                for(int k=0;k<per_body;++k)
                {
                    const auto i=b*per_body+k;const auto& p=description.spheres[i].center;
                    centers[3*i]=float(f.r[0]*p[0]+f.r[1]*p[1]+f.t[0]);
                    centers[3*i+1]=float(f.r[3]*p[0]+f.r[4]*p[1]+f.t[1]);
                    centers[3*i+2]=float(p[2]+f.t[2]);
                }
            }
            // Include a separated configuration near the declared coordinate
            // limit, and coincident/penetrating sphere centers with stable ties.
            shua_result_v1 global[6]{};
            shua::core::Check(shua_v1_query_centers(contexts[0].get(),centers.data(),count,&config,&global[0],nullptr,0));
            for(int mode=1;mode<5;++mode)
            {
                shua::detail::ScalarRefitScope scope(mode>=3);
                shuaQueryMinimum(contexts[mode].get(),centers,global[mode],mode>=2);
            }
            rigid.query(contexts[5].get(),centers,frames,rigid_result,false);global[5]=rigid_result[0];
            for(int mode=1;mode<6;++mode)same(global[0],global[mode]);
            for(int mode=0;mode<5;++mode)
            {
                shua::detail::ScalarRefitScope scope(mode>=3);
                shuaQueryGroups(contexts[mode].get(),centers,grouped[mode],seeds[mode],mode>0,mode>=2);
            }
            rigid.query(contexts[5].get(),centers,frames,grouped[5],true);
            for(auto& mode:rigid_modes)
            {
                mode.query(contexts[5].get(),centers,frames,rigid_result,false);same(global[0],rigid_result[0]);
                mode.query(contexts[5].get(),centers,frames,rigid_result,true);
                for(std::size_t i=0;i<rigid_result.size();++i)same(grouped[0][i],rigid_result[i]);
            }
            float full=INFINITY;
            for(std::size_t group=0;group<description.pairs.size();++group)
            {
                for(int mode=1;mode<6;++mode)same(grouped[0][group],grouped[mode][group]);
                const auto& pair=description.pairs[group];
                float best=INFINITY;int ia=-1,ib=-1;
                for(int a=pair.body_a*per_body;a<(pair.body_a+1)*per_body;++a)
                    for(int b=pair.body_b*per_body;b<(pair.body_b+1)*per_body;++b)
                    {
                        const float value=distance(centers.data()+3*a,centers.data()+3*b,
                                                   description.spheres[a].radius,description.spheres[b].radius);
                        const bool before=ia<0 || description.spheres[a].id<description.spheres[ia].id ||
                            (description.spheres[a].id==description.spheres[ia].id && description.spheres[b].id<description.spheres[ib].id);
                        if(value<best || (value==best && before)){best=value;ia=a;ib=b;}
                    }
                const auto& got=grouped[3][group];
                require(got.minimum_distance==best && got.distance_witness.sphere_a==description.spheres[ia].id &&
                        got.distance_witness.sphere_b==description.spheres[ib].id,"minimum disagrees with exhaustive FP32 enumeration");
                full=std::min(full,best);
            }
            require(global[3].minimum_distance==full,"global minimum omitted a pair");
            for(float cap:{.00102f,.05f,.2f})
            {
                thresholded.query(contexts[5].get(),centers,frames,rigid_result,false,cap);
                const auto& bounded=rigid_result[0];
                require(bounded.coverage_complete,"threshold query omitted a pair");
                if(full<=cap)same(global[0],bounded);
                else
                {
                    require(!bounded.distance_complete && !bounded.distance_computed && bounded.minimum_distance==cap,
                            "threshold certificate mislabeled an exact distance");
                    ++threshold_certificates;
                }
            }
        }
        require(threshold_certificates>0,"self validation bound was never used");
        const auto saved=centers[0];
        for(float bad:{NAN,INFINITY,2.01f})
        {
            centers[0]=bad;bool failed_global=false,failed_groups=false;
            try {shua_result_v1 out{};shuaQueryMinimum(contexts[4].get(),centers,out,true);}catch(const std::exception&){failed_global=true;}
            try {shuaQueryGroups(contexts[4].get(),centers,grouped[4],seeds[4],true,true);}catch(const std::exception&){failed_groups=true;}
            bool failed_rigid=false;
            try{rigid_modes[0].query(contexts[5].get(),centers,frames,rigid_result,false);}catch(const std::exception&){failed_rigid=true;}
            require(failed_global&&failed_groups&&failed_rigid,"out-of-domain input accepted");
        }
        centers[0]=saved;
        shua_result_v1 expected{},actual{};
        shua::core::Check(shua_v1_query_centers(contexts[0].get(),centers.data(),count,&config,&expected,nullptr,0));
        shuaQueryMinimum(contexts[4].get(),centers,actual,true);same(expected,actual);
        rigid_modes[0].query(contexts[5].get(),centers,frames,rigid_result,false);same(expected,rigid_result[0]);
        const auto saved_frame=frames[0];frames[0].r[0]=2;bool failed_frame=false;
        try{rigid_modes[0].query(contexts[5].get(),centers,frames,rigid_result,false);}catch(const std::exception&){failed_frame=true;}
        require(failed_frame,"nonrigid frame accepted");frames[0]=saved_frame;
        rigid_modes[0].query(contexts[5].get(),centers,frames,rigid_result,false);same(expected,rigid_result[0]);
        require(!shua::detail::scalar_refit_gather && !shua::detail::sphere_sah_bvh,"query scope leaked");
        std::cout<<"240 poses, 15 groups, 511 spheres, complete FP32 enumeration, partial leaves, changing/stable ties, overlaps, global/group minima and rejection recovery passed\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
