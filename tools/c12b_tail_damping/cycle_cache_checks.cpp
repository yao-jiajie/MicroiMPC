#include "cycle_geometry_cache.h"
#include <iostream>
using namespace microi_mpc;
void require(bool ok,const char* what){if(!ok)throw std::runtime_error(what);}
struct Source final:collision::PredictionGeometryProvider
{
    int calls=0;bool jitter=false;
    Result<double> query(collision::CollisionQuery& q,const JointPosition& p,const JointPosition& r,std::vector<cbf::CbfRow>& rows) override
    {return queryWithClearance(q,{p,r,&rows});}
    Result<double> queryWithClearance(collision::CollisionQuery&,const collision::PredictionGeometryRequest& r) override
    {
        ++calls;if(r.anchor[0]>10)return Result<double>::failure(ErrorCode::kModelError,"unknown domain");
        r.rows->resize(1);auto& row=(*r.rows)[0];row={};row.h=r.anchor[0]-.1+r.environment_clearance_reduction_m;
        row.grad[0]=1+r.maximum_deviation[0]+(jitter?1:0);row.link_index=1;row.active=true;
        row.pair_key=r.required_pairs && !r.required_pairs->empty()?r.required_pairs->front():"source";
        return Result<double>::success(row.h);
    }
};
int main()
{
    try
    {
        collision::CollisionQuery q;auto source=std::make_shared<Source>();
        experiment::CycleGeometryCache cache(source);cache.beginCycle(2,20);
        std::vector<cbf::CbfRow> rows;collision::PredictionGeometryRequest request{{},{},&rows};
        auto run=[&](const collision::PredictionGeometryRequest& item){auto r=cache.queryBatch(q,{item});require(bool(r),r.message.c_str());return r;};
        run(request);const auto first=rows[0];const int calls=source->calls;
        run(request);require(rows[0].h==first.h && rows[0].grad==first.grad,"exact rows changed");
        require(source->calls==calls+1 && cache.statistics().back()["hits"]==1,"full-hit live-scene guard missing");
        auto changed=request;changed.maximum_deviation[0]=.01;run(changed);
        require(rows[0].grad[0]==1.01,"radius change aliased old gradient");
        changed=request;changed.clearance_only=true;run(changed);
        changed=request;changed.environment_clearance_reduction_m=.001;run(changed);
        require(rows[0].h==-.099,"clearance change aliased old distance");
        std::vector<std::string> required={"retained-identity"};changed=request;changed.required_pairs=&required;run(changed);
        require(rows[0].pair_key==required[0],"required identity was lost");
        require(cache.statistics().back()["hits"]==1,"different request keys were reused");
        cache.beginCycle(3,20);run(request);require(cache.statistics().back()["hits"]==0,"cross-cycle reuse occurred");
        collision::CollisionQuery other;bool rejected=false;
        try{cache.queryBatch(other,{request});}catch(const std::runtime_error&){rejected=true;}
        require(rejected,"changed scene/query identity reused cache");
        const auto saved=q.config().safe_distance_m;const_cast<collision::CollisionQuery::Config&>(q.config()).safe_distance_m=.04;
        rejected=false;try{run(request);}catch(const std::runtime_error&){rejected=true;}
        require(rejected,"changed query configuration reused cache");
        const_cast<collision::CollisionQuery::Config&>(q.config()).safe_distance_m=saved;
        changed=request;changed.anchor[0]=11;auto failed=cache.queryBatch(q,{changed});require(!failed,"unknown domain was cached as free");
        {
            experiment::CycleGeometryCache shadow(source,true,true);shadow.beginCycle(2,20);
            require(bool(shadow.queryBatch(q,{request})),"shadow initial query failed");source->jitter=true;
            require(!shadow.queryBatch(q,{request}),"shadow failed to detect changed gradient");source->jitter=false;
        }
        {
            auto p=std::make_shared<Source>();experiment::CycleGeometryCache bounded(p);bounded.beginCycle(2,20);
            std::vector<std::vector<cbf::CbfRow>> output(1025);std::vector<collision::PredictionGeometryRequest> batch;
            for(int i=0;i<1025;++i){auto item=request;item.anchor[0]=i*.000001;item.rows=&output[i];batch.push_back(item);}
            require(bool(bounded.queryBatch(q,batch)),"overflow truncated initial geometry");
            require(bool(bounded.queryBatch(q,batch)),"overflow truncated repeated geometry");
            require(p->calls==1538 && bounded.statistics().back()["hits"]==512 &&
                bounded.statistics().back()["overflow"].get<int>()>0,"overflow did not continue fresh queries");
        }
        std::cout<<"Exact keys, same-mode/radius/clearance/identity isolation, cycle reset, live-scene guard, shadow mismatch, domain failure and fresh overflow checks passed\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
