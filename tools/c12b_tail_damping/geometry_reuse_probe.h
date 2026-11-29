#pragma once
#include "experimental_bspline_provider.h"
#include <map>
#include <tuple>

namespace microi_mpc::experiment
{
    // Observation only: every request still reaches the original provider.
    // Exact-key counts decide whether a cache is worth implementing.
    class GeometryReuseProbe final : public collision::PredictionGeometryProvider
    {
        using Key=std::tuple<JointPosition,JointPosition,bool,double,std::vector<std::string>>;
        std::shared_ptr<BsplineProvider> source_;
        std::map<Key,int> requests_;
        std::map<JointPosition,std::array<int,2>> poses_;
        struct Stats
        {
            std::uint32_t seq=0;std::size_t target=0,queries=0,batches=0,repeated=0,full_repeated=0,value_repeated=0,mixed=0,poses=0;
        } current_;
        std::vector<Stats> history_;
        bool active_=false;
        void record(const collision::PredictionGeometryRequest& r)
        {
            if(!active_)return;
            if(current_.queries++>=4096)throw std::runtime_error("geometry observation capacity exhausted");
            std::vector<std::string> required=r.required_pairs?*r.required_pairs:std::vector<std::string>{};
            Key key{r.anchor,r.maximum_deviation,r.clearance_only,r.environment_clearance_reduction_m,std::move(required)};
            const bool repeated=requests_[std::move(key)]++>0;
            if(repeated){++current_.repeated;if(r.clearance_only)++current_.value_repeated;else ++current_.full_repeated;}
            auto& counts=poses_[r.anchor];
            if(counts[r.clearance_only?0:1]>0)++current_.mixed;
            ++counts[r.clearance_only?1:0];current_.poses=poses_.size();
        }
    public:
        explicit GeometryReuseProbe(std::shared_ptr<BsplineProvider> source):source_(std::move(source))
        {history_.reserve(64000);}
        void beginCycle(std::uint32_t seq,std::size_t target)
        {
            if(active_)history_.push_back(current_);
            requests_.clear();poses_.clear();current_={};current_.seq=seq;current_.target=target;active_=true;
        }
        nlohmann::json statistics() const
        {
            nlohmann::json out=nlohmann::json::array();
            const auto emit=[&](const Stats& s){out.push_back({{"seq",s.seq},{"target_index",s.target},
                {"queries",s.queries},{"batches",s.batches},{"unique_poses",s.poses},{"exact_repeats",s.repeated},
                {"full_repeats",s.full_repeated},{"clearance_repeats",s.value_repeated},{"mixed_mode_queries",s.mixed}});};
            for(const auto& s:history_)emit(s);if(active_)emit(current_);return out;
        }
        bool usesBatchQueries() const noexcept override{return source_->usesBatchQueries();}
        bool supportsScheduledClearance() const noexcept override{return source_->supportsScheduledClearance();}
        bool supportsClearanceQueries() const noexcept override{return source_->supportsClearanceQueries();}
        Result<double> queryWithClearance(collision::CollisionQuery& q,const collision::PredictionGeometryRequest& r) override
        {record(r);return source_->queryWithClearance(q,r);}
        Result<double> query(collision::CollisionQuery& q,const JointPosition& p,const JointPosition& radius,std::vector<cbf::CbfRow>& rows) override
        {return queryWithClearance(q,{p,radius,&rows});}
        Result<double> queryWorkingSet(collision::CollisionQuery& q,const JointPosition& p,const JointPosition& radius,
            const std::vector<std::string>& required,std::vector<cbf::CbfRow>& rows) override
        {return queryWithClearance(q,{p,radius,&rows,false,&required});}
        Result<double> queryClearance(collision::CollisionQuery& q,const JointPosition& p,std::vector<cbf::CbfRow>& rows) override
        {return queryWithClearance(q,{p,{},&rows,true});}
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& q,const std::vector<collision::PredictionGeometryRequest>& r) override
        {if(active_)++current_.batches;for(const auto& item:r)record(item);return source_->queryBatch(q,r);}
    };
}
