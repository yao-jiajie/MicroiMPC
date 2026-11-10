#pragma once
#include "model/model.hpp"

namespace shua::detail
{
    inline thread_local bool sphere_sah_bvh = false;
    struct SahBuildScope
    {
        bool previous;
        explicit SahBuildScope(bool enabled):previous(sphere_sah_bvh){sphere_sah_bvh=enabled;}
        ~SahBuildScope(){sphere_sah_bvh=previous;}
    };
    struct SphereBuildBox
    {
        double lo[3]{inf,inf,inf},hi[3]{-inf,-inf,-inf};
        void include(const shua_sphere_v1& sphere)
        {
            for(int d=0;d<3;++d)
            {lo[d]=std::min(lo[d],double(sphere.center[d])-sphere.radius);hi[d]=std::max(hi[d],double(sphere.center[d])+sphere.radius);}
        }
        double area() const
        {
            const double x=hi[0]-lo[0],y=hi[1]-lo[1],z=hi[2]-lo[2];
            return 2*(x*y+y*z+z*x);
        }
    };
    inline int sahPartition(Model& model,int begin,int end)
    {
        const int count=end-begin;
        std::vector<int> sorted(count),best;
        std::vector<double> prefix(count),suffix(count);
        double cost=inf;int split=-1;
        for(int axis=0;axis<3;++axis)
        {
            std::copy(model.order.begin()+begin,model.order.begin()+end,sorted.begin());
            std::sort(sorted.begin(),sorted.end(),[&](int a,int b){
                const auto& x=model.spheres[a];const auto& y=model.spheres[b];
                return x.center[axis]!=y.center[axis] ? x.center[axis]<y.center[axis] : x.id<y.id;
            });
            SphereBuildBox box;
            for(int i=0;i<count;++i){box.include(model.spheres[sorted[i]]);prefix[i]=box.area();}
            box=SphereBuildBox{};
            for(int i=count-1;i>=0;--i){box.include(model.spheres[sorted[i]]);suffix[i]=box.area();}
            // Eight-sphere leaves retain the native AVX2 width and the same
            // sphere inventory. Only startup partitioning changes.
            for(int at=8;at<count;at+=8)
            {
                const double candidate=at*prefix[at-1]+(count-at)*suffix[at];
                if(candidate<cost){cost=candidate;split=at;best=sorted;}
            }
        }
        require(split>0 && split<count,"invalid sphere SAH partition");
        std::copy(best.begin(),best.end(),model.order.begin()+begin);
        return begin+split;
    }
}
