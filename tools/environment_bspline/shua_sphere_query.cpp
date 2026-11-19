#include "shua_sphere_bounds.h"
#include "execution/context.hpp"
#include "shua_rounding.h"
#include <cstring>

namespace microi_mpc::experiment
{
    void SelfSphereBounds::query(void* pointer,const std::vector<float>& centers,
                                 const std::array<RigidFrame,7>& frames,
                                 std::vector<shua_result_v1>& results,bool groups,float distance_cap)
    {
        using namespace shua::detail;
        auto& context=*static_cast<Context*>(pointer);
        if(context.busy.test_and_set())throw std::logic_error("sphere bounds context busy");
        struct Release {Context& c;~Release(){c.busy.clear();}}release{context};
        const auto& m=*context.model;auto& s=context.scratch.front();
        require(!std::isnan(distance_cap) && distance_cap>0 && (!groups || std::isinf(distance_cap)),
                "distance cap requires a positive global validation threshold");
        require(m.bodies.size()<=7 && centers.size()==3*m.spheres.size() && m.max_radius<=1,"sphere bound inventory mismatch");
        // Range validation includes NaN/Inf (ordered compare). It remains a
        // complete input scan, with eight FP32 coordinates checked per load.
        std::size_t coordinate=0;
        const auto sign=_mm256_set1_ps(-0.f),domain=_mm256_set1_ps(2.f);
        for(;coordinate+8<=centers.size();coordinate+=8)
        {
            const auto magnitude=_mm256_andnot_ps(sign,_mm256_loadu_ps(centers.data()+coordinate));
            require(_mm256_movemask_ps(_mm256_cmp_ps(magnitude,domain,_CMP_LE_OQ))==255,
                    "sphere bound input outside +/-2 m");
        }
        for(;coordinate<centers.size();++coordinate)
            require(std::isfinite(centers[coordinate]) && std::abs(centers[coordinate])<=2,"sphere bound input outside +/-2 m");
        for(const auto& f:frames)
        {
            for(double t:f.t)require(std::isfinite(t) && std::abs(t)<=4,"sphere frame translation outside domain");
            for(int i=0;i<3;++i)for(int j=0;j<3;++j)
            {double v=0;for(int k=0;k<3;++k)v+=f.r[3*k+i]*f.r[3*k+j];
             require(std::isfinite(v) && std::abs(v-(i==j?1.:0.))<1e-10,"sphere bounds require rigid frames");}
        }
        if(model!=context.model.get())
        {
            frame_ready.fill(false);
            model=context.model.get();local.resize(m.nodes.size());world.resize(m.nodes.size());seeds.assign(m.pairs.size(),{-1,-1});
            node_epochs.assign(m.nodes.size(),0);
            for(std::size_t i=0;i<m.nodes.size();++i)
            {
                const auto& n=m.nodes[i];auto& ball=local[i];ball.body=m.spheres[m.order[n.begin]].body;
                double lo[3]{INFINITY,INFINITY,INFINITY},hi[3]{-INFINITY,-INFINITY,-INFINITY};
                for(int at=n.begin;at<n.end;++at)for(int d=0;d<3;++d)
                {const auto x=m.spheres[m.order[at]].center[d];lo[d]=std::min(lo[d],x);hi[d]=std::max(hi[d],x);}
                for(int d=0;d<3;++d)ball.center[d]=(lo[d]+hi[d])*.5;
                ball.radius=0;
                for(int at=n.begin;at<n.end;++at)
                {
                    const auto& sphere=m.spheres[m.order[at]];
                    require(sphere.body==ball.body,"sphere bound crosses rigid bodies");
                    double ds=0;for(int d=0;d<3;++d){const auto x=sphere.center[d]-ball.center[d];ds+=x*x;}
                    ball.radius=std::max(ball.radius,nextUp(std::sqrt(ds)+sphere.radius+1e-12));
                }
                if(tight)
                {
                    auto center=ball.center,best_center=center;double best_radius=ball.radius;
                    for(int iteration=1;iteration<=128;++iteration)
                    {
                        double far=-1,dist=0;int winner=n.begin;
                        for(int at=n.begin;at<n.end;++at)
                        {
                            const auto& sphere=m.spheres[m.order[at]];double square=0;
                            for(int d=0;d<3;++d){const double x=sphere.center[d]-center[d];square+=x*x;}
                            const double distance=std::sqrt(square),r=distance+sphere.radius;
                            if(r>far){far=r;dist=distance;winner=at;}
                        }
                        if(far+1e-12<best_radius){best_radius=nextUp(far+1e-12);best_center=center;}
                        const auto& sphere=m.spheres[m.order[winner]];
                        if(dist>1e-15)for(int d=0;d<3;++d)
                            center[d]+=(sphere.center[d]-center[d])*(1+sphere.radius/dist)/double(iteration+1);
                        else center[iteration%3]+=sphere.radius/double(iteration+1);
                    }
                    ball.center=best_center;ball.radius=0;
                    // Recompute enclosure from every original sphere. The
                    // center search is only a startup heuristic, never a
                    // substitute for the complete containment bound.
                    for(int at=n.begin;at<n.end;++at)
                    {const auto& p=m.spheres[m.order[at]];double d=0;for(int axis=0;axis<3;++axis){const auto x=p.center[axis]-ball.center[axis];d+=x*x;}
                     ball.radius=std::max(ball.radius,nextUp(std::sqrt(d)+p.radius+1e-12));}
                }

            }
        }
        std::array<bool,7> changed{};
        for(std::size_t body=0;body<frames.size();++body)
        {
            changed[body]=!frame_ready[body] ||
                std::memcmp(frames[body].r.data(),previous_frames[body].r.data(),9*sizeof(double)) ||
                std::memcmp(frames[body].t.data(),previous_frames[body].t.data(),3*sizeof(double));
            previous_frames[body]=frames[body];frame_ready[body]=true;
            if(changed[body] && ++frame_epochs[body]==0)
            {++frame_epochs[body];std::fill(node_epochs.begin(),node_epochs.end(),0);}
        }
        const auto place_node=[&](std::size_t i) -> const Ball&
        {
            const auto& x=local[i];auto& y=world[i];
            if(node_epochs[i]!=frame_epochs[x.body])
            {
                const auto& f=frames[x.body];y.radius=x.radius;
                for(int d=0;d<3;++d){y.center[d]=f.t[d];for(int k=0;k<3;++k)y.center[d]+=f.r[3*d+k]*x.center[k];}
                node_epochs[i]=frame_epochs[x.body];++world_node_updates;
            }
            return y;
        };
        // A pruned subtree needs no world-space descendants. Any node that is
        // consulted is placed from this pose before its bound is read. Epochs
        // compare exact body frames; no old distance or moving bound is reused.
        if(!lazy_world)for(std::size_t i=0;i<local.size();++i)
            if(changed[local[i].body])place_node(i);
        for(std::size_t at=0;at<m.order.size();++at)
        {const int id=m.order[at];s.x[at]=centers[3*id];s.y[at]=centers[3*id+1];s.z[at]=centers[3*id+2];}
        const auto ds=[&](int a,int b){
            const auto& first=lazy_world?place_node(a):world[a];
            const auto& second=lazy_world?place_node(b):world[b];
            double value=0;for(int d=0;d<3;++d){const auto x=first.center[d]-second.center[d];value+=x*x;}return value;};
        const auto radii=[&](int a,int b){return local[a].radius+local[b].radius;};
        const auto pointDistance=[&](int a,int b){
            const float x=centers[3*a]-centers[3*b],y=centers[3*a+1]-centers[3*b+1],z=centers[3*a+2]-centers[3*b+2];
            return (std::sqrt((x*x+y*y)+z*z)-m.spheres[a].radius)-m.spheres[b].radius;
        };
        results.resize(groups?m.pairs.size():1);
        float best=distance_cap;int wa=-1,wb=-1,wp=-1;std::uint64_t tested=0;
        const auto accept=[&](int pi,int a,int b,float value){
            const bool earlier=wp<0 || m.pairs[pi].id<m.pairs[wp].id ||
                (m.pairs[pi].id==m.pairs[wp].id && (m.spheres[a].id<m.spheres[wa].id ||
                (m.spheres[a].id==m.spheres[wa].id && m.spheres[b].id<m.spheres[wb].id)));
            if(value<best || (value==best && earlier)){best=value;wp=pi;wa=a;wb=b;}
        };
        const auto publish=[&](shua_result_v1& out){
            context.initialize(out);
            if(wp<0 && std::isfinite(distance_cap))
            {
                // Every enabled pair was covered by fresh enclosing bounds or
                // original FP32 leaves. This is a lower bound, not a distance
                // witness: do not mark an exact distance reduction complete.
                out.checked=out.coverage_complete=1;
                out.distance_computed=out.distance_complete=0;
                out.minimum_distance=distance_cap;
                out.minimum_clearance=double(distance_cap)-.001;
                out.status=0;out.checks=tested;
                return;
            }
            require(wp>=0,"sphere bounds omitted all witnesses");
            out.checked=out.coverage_complete=out.distance_computed=out.distance_complete=1;
            out.minimum_distance=best;out.minimum_clearance=double(best)-.001;out.status=out.minimum_clearance<=0?1:0;out.checks=tested;
            const auto& p=m.pairs[wp];out.distance_witness=out.clearance_witness={p.id,m.bodies[p.body_a].id,m.bodies[p.body_b].id,m.spheres[wa].id,m.spheres[wb].id,-1};
        };
        // A global reduction needs a tight upper bound before visiting the
        // first pair. All hints are re-evaluated at the current pose; they
        // never replace the complete traversal or preserve an old distance.
        if(!groups)for(std::size_t pi=0;pi<m.pairs.size();++pi)
            if(seeds[pi][0]>=0){++tested;accept(pi,seeds[pi][0],seeds[pi][1],pointDistance(seeds[pi][0],seeds[pi][1]));}
        for(std::size_t pi=0;pi<m.pairs.size();++pi)
        {
            const auto& pair=m.pairs[pi];require(!pair.kind && pair.category==1,"sphere bounds require self pairs");
            if(groups){best=INFINITY;wa=wb=wp=-1;tested=0;}
            if(groups && seeds[pi][0]>=0){++tested;accept(pi,seeds[pi][0],seeds[pi][1],pointDistance(seeds[pi][0],seeds[pi][1]));}
            const int ra=m.roots[pair.body_a],rb=m.roots[pair.body_b];s.stack.clear();s.stack.push_back({ra,rb,ds(ra,rb)});
            Visit next{};
            bool next_ready=false;
            while(next_ready || !s.stack.empty())
            {
                Visit entry;
                if(next_ready){entry=next;next_ready=false;}
                else {entry=s.stack.back();s.stack.pop_back();}
                ++node_tests;
                // Enclosing spheres are rigid local bounds, transformed once.
                // Squared comparison uses a positive outward distance reserve;
                // original FP32 leaf evaluation and stable ties stay unchanged.
                const double limit=radii(entry.a,entry.b)+double(best)+5e-5;
                if(limit<0 || entry.bound>limit*limit)continue;
                const auto& a=m.nodes[entry.a];const auto& b=m.nodes[entry.b];
                if(a.left<0 && b.left<0)
                {
                    const auto bx=_mm256_loadu_ps(s.x.data()+b.begin),by=_mm256_loadu_ps(s.y.data()+b.begin),bz=_mm256_loadu_ps(s.z.data()+b.begin),br=_mm256_loadu_ps(s.r.data()+b.begin);
                    for(int i=a.begin;i<a.end;++i)
                    {

                        const auto x=_mm256_sub_ps(_mm256_set1_ps(s.x[i]),bx),y=_mm256_sub_ps(_mm256_set1_ps(s.y[i]),by),z=_mm256_sub_ps(_mm256_set1_ps(s.z[i]),bz);
                        const auto square=_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(x,x),_mm256_mul_ps(y,y)),_mm256_mul_ps(z,z));
                        const auto values=_mm256_sub_ps(_mm256_sub_ps(_mm256_sqrt_ps(square),_mm256_set1_ps(s.r[i])),br);
                        int bits=_mm256_movemask_ps(_mm256_cmp_ps(values,_mm256_set1_ps(best),_CMP_LE_OQ))&((1<<(b.end-b.begin))-1);tested+=b.end-b.begin;
                        if(bits){float v[8];_mm256_storeu_ps(v,values);while(bits){int lane=__builtin_ctz(bits);bits&=bits-1;accept(pi,m.order[i],m.order[b.begin+lane],v[lane]);}}
                    }
                }
                else
                {
                    const bool split=a.left>=0 && (b.left<0 || a.end-a.begin>=b.end-b.begin);

                    Visit x{split?a.left:entry.a,split?entry.b:b.left,0},y{split?a.right:entry.a,split?entry.b:b.right,0};
                    x.bound=ds(x.a,x.b);y.bound=ds(y.a,y.b);
                    const auto score=[&](const Visit& v){double r=radii(v.a,v.b)+std::max(0.f,best);return v.bound-r*r;};
                    if(near_first)
                    {
                        if(score(x)>=score(y))std::swap(x,y);
                        // Descend the near child in registers. The far child
                        // may already be excluded by the same outward bound;
                        // later improvements can only reduce this upper bound.
                        const double far_limit=radii(y.a,y.b)+double(best)+5e-5;
                        if(far_limit>=0 && y.bound<=far_limit*far_limit)s.stack.push_back(y);
                        next=x;next_ready=true;
                    }
                    else if(score(x)<score(y)){s.stack.push_back(y);s.stack.push_back(x);}else{s.stack.push_back(x);s.stack.push_back(y);}
                }
            }
            if(wp==int(pi))seeds[pi]={wa,wb};
            if(groups){publish(results[pi]);checks+=tested;}
        }
        if(!groups){publish(results[0]);checks+=tested;}
    }
}
