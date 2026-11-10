// Independent specialization of the pinned SHUA sphere-only complete-distance
// query. The model, refit, FP32 leaf expression and stable witness IDs are the
// original ones. This path never handles maps, contacts or early exit.
#include "shua_group_query.h"
#include "execution/context.hpp"
#include "geometry/geometry.hpp"
#include "shua_rounding.h"

namespace shua::detail
{
    namespace
    {
        inline double boxLower(const Box& a, const Box& b)
        {
            double hi = -inf, sum = 0, mag = std::max(a.magnitude,b.magnitude);
            if (!std::isfinite(mag)) return -inf;
            for (int d=0;d<3;++d)
            {
                const double gap=std::max(double(a.lo[d])-b.hi[d],double(b.lo[d])-a.hi[d]);
                hi=std::max(hi,gap);
                if (gap>0) sum+=gap*gap;
            }
            return (hi>0 ? std::sqrt(sum) : hi)-64*std::numeric_limits<float>::epsilon()*mag-1e-7;
        }
        inline float seedDistance(const Model& model,const Scratch& s,int ia,int ib)
        {
            const float* a=s.centers.data()+3*std::size_t(ia);
            const float* b=s.centers.data()+3*std::size_t(ib);
            const auto dx=_mm_sub_ss(_mm_set_ss(a[0]),_mm_set_ss(b[0]));
            const auto dy=_mm_sub_ss(_mm_set_ss(a[1]),_mm_set_ss(b[1]));
            const auto dz=_mm_sub_ss(_mm_set_ss(a[2]),_mm_set_ss(b[2]));
            const auto ds=_mm_add_ss(_mm_add_ss(_mm_mul_ss(dx,dx),_mm_mul_ss(dy,dy)),_mm_mul_ss(dz,dz));
            return _mm_cvtss_f32(_mm_sub_ss(_mm_sub_ss(_mm_sqrt_ss(ds),_mm_set_ss(model.spheres[ia].radius)),
                                         _mm_set_ss(model.spheres[ib].radius)));
        }
        inline void pairedLower(const Box& a0,const Box& b0,const Box& a1,const Box& b1,double& x,double& y)
        {
            if(!std::isfinite(std::max(a0.magnitude,b0.magnitude)) || !std::isfinite(std::max(a1.magnitude,b1.magnitude)))
            {x=boxLower(a0,b0);y=boxLower(a1,b1);return;}
            auto hi=_mm_set1_pd(-inf),sum=_mm_setzero_pd();
            const auto zero=_mm_setzero_pd();
            for(int d=0;d<3;++d)
            {
                const auto gap=_mm_max_pd(_mm_sub_pd(_mm_setr_pd(a0.lo[d],a1.lo[d]),_mm_setr_pd(b0.hi[d],b1.hi[d])),
                                          _mm_sub_pd(_mm_setr_pd(b0.lo[d],b1.lo[d]),_mm_setr_pd(a0.hi[d],a1.hi[d])));
                hi=_mm_max_pd(hi,gap);
                sum=_mm_add_pd(sum,_mm_and_pd(_mm_cmpgt_pd(gap,zero),_mm_mul_pd(gap,gap)));
            }
            const auto norm=_mm_blendv_pd(hi,_mm_sqrt_pd(sum),_mm_cmpgt_pd(hi,zero));
            const auto mag=_mm_setr_pd(std::max(a0.magnitude,b0.magnitude),std::max(a1.magnitude,b1.magnitude));
            const auto result=_mm_sub_pd(_mm_sub_pd(norm,_mm_mul_pd(_mm_set1_pd(64*std::numeric_limits<float>::epsilon()),mag)),_mm_set1_pd(1e-7));
            double values[2];_mm_storeu_pd(values,result);x=values[0];y=values[1];
        }
    }

    template<bool Paired>
    void minimumRangeImpl(Context& context,Scratch& s,shua_result_v1& r,std::size_t first,std::size_t last)
    {
        const auto& model=*context.model;
        context.initialize(r);
        r.checked=r.coverage_complete=r.distance_computed=r.distance_complete=1;
        r.status=0;
        float best=INFINITY;
        int winner_pair=-1,winner_a=-1,winner_b=-1;
        double limit=inf;
        float cutoff=INFINITY;
        bool unknown=false;
        const auto accept=[&](std::size_t pi,int ia,int ib,float distance)
        {
            if (!std::isfinite(distance)) {unknown=true;return;}
            if (distance>best) return;
            const auto& pair=model.pairs[pi];
            if(distance==best && winner_pair>=0)
            {
                const bool before=pair.id<model.pairs[winner_pair].id ||
                    (pair.id==model.pairs[winner_pair].id && (model.spheres[ia].id<model.spheres[winner_a].id ||
                     (model.spheres[ia].id==model.spheres[winner_a].id && model.spheres[ib].id<model.spheres[winner_b].id)));
                if(!before)return;
            }
            const bool changed=distance!=best;
            best=distance;winner_pair=pi;winner_a=ia;winner_b=ib;
            if (changed)
            {
                // Preserve the original bound/cutoff rounding, including ties.
                const double clear=double(best)-.001;
                limit=std::max(double(best),nextUp(nextUp(clear)+.001));
                cutoff=nextUp(float(limit));
            }
        };
        if (s.seed_safe && s.seed_pair>=int(first) && s.seed_pair<int(last))
        {
            ++r.checks;
            accept(s.seed_pair,s.seed_a,s.seed_b,seedDistance(model,s,s.seed_a,s.seed_b));
        }
        for (std::size_t pi=first;pi<last;++pi)
        {
            const auto& pair=model.pairs[pi];
            const int ra=model.roots[pair.body_a],rb=model.roots[pair.body_b];
            require(!pair.kind && pair.category && ra>=0 && rb>=0,"minimum kernel requires complete sphere self pairs");
            s.stack.clear();
            s.stack.push_back({ra,rb,boxLower(s.boxes[ra],s.boxes[rb])});
            while (!s.stack.empty())
            {
                auto visit=s.stack.back();s.stack.pop_back();

                if (visit.bound>limit) continue;
                const auto& a=model.nodes[visit.a];const auto& b=model.nodes[visit.b];
                if (a.left<0 && b.left<0)
                {
                    const int count=b.end-b.begin;
                    // Scratch owns eight extra initialized entries. Whole-width
                    // loads are valid even on partial leaves; inactive lanes
                    // never enter the reduction. Entry validation bounds all
                    // centers by 2 m and radii by 1 m, so ds<=48 and every
                    // active/inactive FP32 distance is finite without a second
                    // per-row nonfinite test. No contact is omitted.
                    const auto bx=_mm256_loadu_ps(s.x.data()+b.begin);
                    const auto by=_mm256_loadu_ps(s.y.data()+b.begin);
                    const auto bz=_mm256_loadu_ps(s.z.data()+b.begin);
                    const auto br=_mm256_loadu_ps(s.r.data()+b.begin);
                    for (int i=a.begin;i<a.end;++i)
                    {
                        const auto dx=_mm256_sub_ps(_mm256_set1_ps(s.x[i]),bx);
                        const auto dy=_mm256_sub_ps(_mm256_set1_ps(s.y[i]),by);
                        const auto dz=_mm256_sub_ps(_mm256_set1_ps(s.z[i]),bz);
                        const auto ds=_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(dx,dx),_mm256_mul_ps(dy,dy)),_mm256_mul_ps(dz,dz));

                        const auto distances=_mm256_sub_ps(_mm256_sub_ps(_mm256_sqrt_ps(ds),_mm256_set1_ps(s.r[i])),br);
                        r.checks+=count;
                        const auto candidate=_mm256_cmp_ps(distances,_mm256_set1_ps(cutoff),_CMP_LE_OQ);
                        int bits=_mm256_movemask_ps(candidate)&((1<<count)-1);
                        if (!bits) continue;
                        float values[8];_mm256_storeu_ps(values,distances);
                        while (bits)
                        {
                            const int lane=__builtin_ctz(bits);bits&=bits-1;
                            accept(pi,model.order[i],model.order[b.begin+lane],values[lane]);
                        }
                    }

                }
                else
                {
                    const bool split=a.left>=0 && (b.left<0 || a.end-a.begin>=b.end-b.begin);
                    Visit x{split?a.left:visit.a,split?visit.b:b.left,0};
                    Visit y{split?a.right:visit.a,split?visit.b:b.right,0};
                    if constexpr(Paired)pairedLower(s.boxes[x.a],s.boxes[x.b],s.boxes[y.a],s.boxes[y.b],x.bound,y.bound);
                    else
                    {
                        x.bound=boxLower(s.boxes[x.a],s.boxes[x.b]);
                        y.bound=boxLower(s.boxes[y.a],s.boxes[y.b]);
                    }
                    if (x.bound<y.bound)
                    {
                        if(y.bound<=limit)s.stack.push_back(y);
                        if(x.bound<=limit)s.stack.push_back(x);
                    }
                    else
                    {
                        if(x.bound<=limit)s.stack.push_back(x);
                        if(y.bound<=limit)s.stack.push_back(y);
                    }
                }
            }

        }
        s.seed_pair=winner_pair;s.seed_a=winner_a;s.seed_b=winner_b;
        if (unknown || winner_pair<0)
        {
            r.status=2;r.reason|=8;r.coverage_complete=r.distance_complete=0;
            return;
        }
        const auto& pair=model.pairs[winner_pair];
        r.minimum_distance=best;r.minimum_clearance=double(best)-.001;
        r.distance_witness=r.clearance_witness={pair.id,model.bodies[pair.body_a].id,model.bodies[pair.body_b].id,
                                               model.spheres[winner_a].id,model.spheres[winner_b].id,-1};
        r.status=r.minimum_clearance<=0 ? 1 : 0;
    }
    void minimumRange(Context& context,Scratch& s,shua_result_v1& r,std::size_t first,std::size_t last,bool paired)
    {
        if(paired)minimumRangeImpl<true>(context,s,r,first,last);
        else minimumRangeImpl<false>(context,s,r,first,last);
    }
}

namespace microi_mpc::experiment
{

    void shuaQueryMinimum(void* pointer,const std::vector<float>& centers,shua_result_v1& result,bool paired_bounds)
    {
        using namespace shua::detail;
        require(pointer,"null minimum SHUA context");
        auto& context=*static_cast<Context*>(pointer);
        if(context.busy.test_and_set())throw std::logic_error("minimum SHUA context busy");
        struct Release {Context& c;~Release(){c.busy.clear();}}release{context};
        require(context.maps.empty() && centers.size()==3*context.model->spheres.size(),"minimum SHUA inventory mismatch");
        require(context.model->max_radius<=1,"minimum SHUA radius exceeds 1 m");
        for(float v:centers)require(std::isfinite(v) && std::abs(v)<=2,"minimum SHUA center outside +/-2 m");
        auto& scratch=context.scratch.front();
        std::copy(centers.begin(),centers.end(),scratch.centers.begin());
        refit(*context.model,scratch);
        minimumRange(context,scratch,result,0,context.model->pairs.size(),paired_bounds);
    }
}
