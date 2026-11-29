#pragma once
#include <microi_mpc/collision/prediction_geometry_provider.h>
#include <algorithm>
#include <array>
#include <memory>
#include <nlohmann/json.hpp>
#include <cstring>
#include <stdexcept>

namespace microi_mpc::experiment
{
    // Exact request reuse, bounded to one static-scene compute cycle. No
    // near-pose, temporal certificate, clearance-mode conversion or row removal.
    class CycleGeometryCache final : public collision::PredictionGeometryProvider
    {
        static constexpr int capacity=512,table_size=1024,row_capacity=30,required_capacity=18;
        struct Entry
        {
            JointPosition q{},radius{};double reduction=0,value=0;bool clearance=false;
            std::array<std::string,required_capacity> required;int required_count=0,row_count=0;
            std::vector<cbf::CbfRow> rows;
            std::uint64_t hash=0;bool valid=false;
        };
        std::shared_ptr<collision::PredictionGeometryProvider> source_;
        std::unique_ptr<Entry[]> entries_=std::make_unique<Entry[]>(capacity);
        std::array<int,table_size> table_{};
        int used_=0;bool active_=false,admitted_=false,enabled_=true,shadow_=false,eligible_=true;
        const collision::CollisionQuery* query_=nullptr;std::uint64_t revision_=0;
        collision::CollisionQuery::Config configuration_;
        struct Stat{std::uint32_t seq=0;std::size_t target=0,requests=0,hits=0,fresh=0,shadow=0,overflow=0;};
        Stat stat_;std::vector<Stat> history_;
        std::vector<collision::PredictionGeometryRequest> pending_;
        std::vector<std::size_t> mapping_;std::vector<int> shadow_entries_;
        std::vector<cbf::CbfRow> live_guard_rows_;
        static void mix(std::uint64_t& h,std::uint64_t x) noexcept{h^=x+0x9e3779b97f4a7c15ULL+(h<<6)+(h>>2);}
        static std::uint64_t hash(const collision::PredictionGeometryRequest& r)
        {
            std::uint64_t h=1469598103934665603ULL;
            const auto number=[&](double x){std::uint64_t bits=0;if(x!=0)std::memcpy(&bits,&x,8);mix(h,bits);};
            for(double x:r.anchor)number(x);for(double x:r.maximum_deviation)number(x);
            number(r.environment_clearance_reduction_m);mix(h,r.clearance_only);
            if(r.required_pairs)for(const auto& key:*r.required_pairs)
            {mix(h,key.size());for(unsigned char c:key)mix(h,c);}
            return h;
        }
        static bool matches(const Entry& e,const collision::PredictionGeometryRequest& r)
        {
            if(e.q!=r.anchor || e.radius!=r.maximum_deviation || e.clearance!=r.clearance_only ||
               e.reduction!=r.environment_clearance_reduction_m || e.required_count!=int(r.required_pairs?r.required_pairs->size():0))return false;
            for(int i=0;i<e.required_count;++i)if(e.required[i]!=(*r.required_pairs)[i])return false;
            return true;
        }
        int find(const collision::PredictionGeometryRequest& r,std::uint64_t h) const
        {
            for(int probe=0;probe<table_size;++probe)
            {
                const int slot=(h+probe)&(table_size-1),index=table_[slot];
                if(index<0)return -1;
                if(entries_[index].valid && entries_[index].hash==h && matches(entries_[index],r))return index;
            }
            return -1;
        }
        void store(const collision::PredictionGeometryRequest& r,double value)
        {
            if(r.clearance_only)return; // observation found only full-row repeats
            if(!r.rows || r.rows->size()>row_capacity || (r.required_pairs && r.required_pairs->size()>required_capacity))return;
            const auto h=hash(r);if(find(r,h)>=0)return;
            if(used_==capacity){++stat_.overflow;return;} // fresh queries continue; no geometry is truncated
            auto& e=entries_[used_];e.q=r.anchor;e.radius=r.maximum_deviation;e.clearance=r.clearance_only;
            e.reduction=r.environment_clearance_reduction_m;e.value=value;e.hash=h;e.valid=true;
            e.required_count=r.required_pairs?r.required_pairs->size():0;
            for(int i=0;i<e.required_count;++i)e.required[i]=(*r.required_pairs)[i];
            e.row_count=r.rows->size();e.rows.resize(e.row_count);
            for(int i=0;i<e.row_count;++i)e.rows[i]=(*r.rows)[i];
            for(int probe=0;probe<table_size;++probe)
            {
                const auto slot=(h+probe)&(table_size-1);
                if(table_[slot]<0){table_[slot]=used_++;return;}
            }
            throw std::runtime_error("exact geometry cache table unexpectedly full");
        }
        void verifyScene(collision::CollisionQuery& q)
        {
            if(!query_){query_=&q;revision_=q.geometryRevision();configuration_=q.config();}
            else if(query_!=&q || revision_!=q.geometryRevision())
                throw std::runtime_error("exact geometry cache scene changed within cycle");
            const auto& c=q.config();
            if(c.activation_distance_m!=configuration_.activation_distance_m || c.max_rows!=configuration_.max_rows ||
               c.max_rows_per_group!=configuration_.max_rows_per_group || c.include_self_collision!=configuration_.include_self_collision ||
               c.self_activation_distance_m!=configuration_.self_activation_distance_m || c.safe_distance_m!=configuration_.safe_distance_m ||
               c.witness_hysteresis_m!=configuration_.witness_hysteresis_m || c.min_gradient_norm!=configuration_.min_gradient_norm)
                throw std::runtime_error("exact geometry cache query configuration changed within cycle");
        }
        static bool sameRow(const cbf::CbfRow& a,const cbf::CbfRow& b)
        {
            return a.h==b.h && a.raw_h==b.raw_h && a.has_raw_h==b.has_raw_h && a.raw_grad==b.raw_grad &&
                a.raw_external_h_dot_m_s==b.raw_external_h_dot_m_s && a.external_h_dot_m_s==b.external_h_dot_m_s &&
                a.pair_key==b.pair_key && a.grad==b.grad && a.link_index==b.link_index &&
                a.is_self_collision==b.is_self_collision && a.linearization_step==b.linearization_step && a.active==b.active &&
                a.step_h==b.step_h && a.step_raw_h==b.step_raw_h && a.step_raw_grad==b.step_raw_grad &&
                a.step_raw_external_h_dot==b.step_raw_external_h_dot && a.step_external_h_dot==b.step_external_h_dot &&
                a.step_grad==b.step_grad && a.step_anchor==b.step_anchor && a.step_anchored==b.step_anchored;
        }
    public:
        explicit CycleGeometryCache(std::shared_ptr<collision::PredictionGeometryProvider> source,bool enabled=true,bool shadow=false)
            :source_(std::move(source)),enabled_(enabled),shadow_(shadow)
        {
            table_.fill(-1);pending_.reserve(4096);mapping_.reserve(4096);shadow_entries_.reserve(4096);history_.reserve(64000);
            for(int i=0;i<capacity;++i)
            {for(auto& key:entries_[i].required)key.reserve(96);entries_[i].rows.resize(row_capacity);
             for(auto& row:entries_[i].rows)row.pair_key.reserve(96);}
            live_guard_rows_.reserve(row_capacity);
        }
        void beginCycle(std::uint32_t seq,std::size_t target,bool eligible=true)
        {
            if(active_)history_.push_back(stat_);
            stat_={};stat_.seq=seq;stat_.target=target;used_=0;table_.fill(-1);admitted_=false;active_=true;query_=nullptr;eligible_=eligible;
        }
        nlohmann::json statistics() const
        {
            nlohmann::json out=nlohmann::json::array();
            const auto emit=[&](const Stat& s){out.push_back({{"seq",s.seq},{"target_index",s.target},{"requests",s.requests},
                {"hits",s.hits},{"fresh",s.fresh},{"shadow_verified",s.shadow},{"overflow",s.overflow}});};
            for(const auto& s:history_)emit(s);if(active_)emit(stat_);return out;
        }
        bool usesBatchQueries() const noexcept override{return source_->usesBatchQueries();}
        bool supportsScheduledClearance() const noexcept override{return source_->supportsScheduledClearance();}
        bool supportsClearanceQueries() const noexcept override{return source_->supportsClearanceQueries();}
        Result<double> queryWithClearance(collision::CollisionQuery& q,const collision::PredictionGeometryRequest& r) override
        {return source_->queryWithClearance(q,r);} // current-pose scalar query stays fresh
        Result<double> query(collision::CollisionQuery& q,const JointPosition& p,const JointPosition& radius,std::vector<cbf::CbfRow>& rows) override
        {return source_->query(q,p,radius,rows);}
        Result<double> queryWorkingSet(collision::CollisionQuery& q,const JointPosition& p,const JointPosition& radius,
            const std::vector<std::string>& required,std::vector<cbf::CbfRow>& rows) override
        {return source_->queryWorkingSet(q,p,radius,required,rows);}
        Result<double> queryClearance(collision::CollisionQuery& q,const JointPosition& p,std::vector<cbf::CbfRow>& rows) override
        {return source_->queryClearance(q,p,rows);}
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& q,const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            using Out=Result<std::vector<double>>;
            if(!active_ || !enabled_ || !eligible_)return source_->queryBatch(q,requests);
            verifyScene(q);stat_.requests+=requests.size();
            if(!admitted_)
            {
                auto result=source_->queryBatch(q,requests);stat_.fresh+=requests.size();if(!result)return result;
                admitted_=std::any_of(result.value.begin(),result.value.end(),[](double h){return h < -1e-5;});
                if(admitted_)for(std::size_t i=0;i<requests.size();++i)store(requests[i],result.value[i]);
                return result;
            }
            std::vector<double> minima(requests.size());pending_.clear();mapping_.clear();shadow_entries_.clear();
            for(std::size_t i=0;i<requests.size();++i)
            {
                const auto& r=requests[i];if(!r.rows)return Out::failure(ErrorCode::kInvalidArgument,"null cache row destination");
                const int hit=r.clearance_only?-1:find(r,hash(r));
                if(hit>=0 && !shadow_)
                {
                    auto& e=entries_[hit];r.rows->swap(e.rows);
                    // Transfer an owned row buffer once instead of allocating
                    // thousands of witness strings on the caller thread.
                    // A consumed entry is never reused as the original result.
                    e.valid=false;minima[i]=e.value;++stat_.hits;
                }
                else {pending_.push_back(r);mapping_.push_back(i);shadow_entries_.push_back(hit);}
            }
            if(!pending_.empty())
            {
                auto result=source_->queryBatch(q,pending_);stat_.fresh+=pending_.size();if(!result)return result;
                if(result.value.size()!=pending_.size())return Out::failure(ErrorCode::kModelError,"cache provider result size mismatch");
                for(std::size_t i=0;i<pending_.size();++i)
                {
                    minima[mapping_[i]]=result.value[i];const auto& request=pending_[i];const int hit=shadow_entries_[i];
                    if(shadow_ && hit>=0)
                    {
                        const auto& e=entries_[hit];bool equal=e.value==result.value[i] && e.row_count==int(request.rows->size());
                        for(int j=0;equal && j<e.row_count;++j)equal=sameRow(e.rows[j],(*request.rows)[j]);
                        if(!equal)return Out::failure(ErrorCode::kModelError,"exact geometry shadow mismatch");
                        ++stat_.shadow;
                    }
                    store(request,result.value[i]);
                }
            }
            else if(!requests.empty())
            {
                // Keep the provider's static-scene/domain verification live
                // even for an entirely repeated batch. One fresh request is
                // also compared bit for bit before returning the cached batch.
                auto request=requests.front();request.rows=&live_guard_rows_;
                auto checked=source_->queryWithClearance(q,request);++stat_.fresh;
                if(!checked)return Out::failure(checked.code,checked.message);
                const auto& cached=*requests.front().rows;
                bool equal=minima.front()==checked.value && cached.size()==live_guard_rows_.size();
                for(std::size_t j=0;equal && j<cached.size();++j)equal=sameRow(cached[j],live_guard_rows_[j]);
                if(!equal)return Out::failure(ErrorCode::kModelError,"exact geometry live-scene guard mismatch");
            }
            if(q.geometryRevision()!=revision_)return Out::failure(ErrorCode::kModelError,"cache scene changed during batch");
            return Out::success(std::move(minima));
        }
    };
}
