#pragma once
#include <microi_mpc/collision/prediction_geometry_provider.h>
#include <memory>
#include <optional>

namespace microi_mpc::experiment
{
    // Exact poses only, uniform clearance only, one prepare/execute cycle.
    // Stores complete-model clearance values; never stores usable gradients.
    class ExactClearanceMemo
    {
        struct Value {JointPosition q;double h;};
        std::vector<Value> values_;
        std::uint64_t revision_=0;
      public:
        void clear() {values_.clear();}
        bool remember(const std::vector<collision::PredictionGeometryRequest>& requests,
                      const std::vector<double>& minima,std::uint64_t revision)
        {
            clear();revision_=revision;
            if(requests.size()!=minima.size())return false;
            for(std::size_t i=0;i<requests.size();++i)
            {
                const auto& r=requests[i];
                if(!std::isfinite(minima[i])) {clear();return false;}
                for(double x:r.anchor)if(!std::isfinite(x)) {clear();return false;}
            }
            values_.reserve(requests.size());
            for(std::size_t i=0;i<requests.size();++i)
                if(requests[i].clearance_only && requests[i].environment_clearance_reduction_m==0)
                    values_.push_back({requests[i].anchor,minima[i]});
            return true;
        }
        std::optional<double> lookup(const JointPosition& q,std::uint64_t revision) const
        {
            if(revision!=revision_)return std::nullopt;
            for(const auto& value:values_)if(value.q==q)return value.h;
            return std::nullopt;
        }
    };

    class RecordingClearanceProvider final : public collision::PredictionGeometryProvider
    {
        std::shared_ptr<collision::PredictionGeometryProvider> inner_;
        ExactClearanceMemo memo_;
        const collision::CollisionQuery* source_=nullptr;
      public:
        explicit RecordingClearanceProvider(std::shared_ptr<collision::PredictionGeometryProvider> p):inner_(std::move(p)){}
        void beginCycle() {memo_.clear();source_=nullptr;}
        std::optional<double> lookup(const JointPosition& q) const
        {return source_?memo_.lookup(q,source_->geometryRevision()):std::nullopt;}
        bool usesBatchQueries() const noexcept override {return inner_->usesBatchQueries();}
        bool supportsScheduledClearance() const noexcept override {return inner_->supportsScheduledClearance();}
        bool supportsClearanceQueries() const noexcept override {return inner_->supportsClearanceQueries();}
        Result<double> query(collision::CollisionQuery& q,const JointPosition& p,const JointPosition& radius,
                             std::vector<cbf::CbfRow>& rows) override {return inner_->query(q,p,radius,rows);}
        Result<double> queryWorkingSet(collision::CollisionQuery& q,const JointPosition& p,const JointPosition& radius,
                             const std::vector<std::string>& required,std::vector<cbf::CbfRow>& rows) override
        {return inner_->queryWorkingSet(q,p,radius,required,rows);}
        Result<double> queryWithClearance(collision::CollisionQuery& q,const collision::PredictionGeometryRequest& r) override
        {return inner_->queryWithClearance(q,r);}
        Result<double> queryClearance(collision::CollisionQuery& q,const JointPosition& p,std::vector<cbf::CbfRow>& rows) override
        {return inner_->queryClearance(q,p,rows);}
        Result<std::vector<double>> queryBatch(collision::CollisionQuery& q,
            const std::vector<collision::PredictionGeometryRequest>& requests) override
        {
            const auto revision=q.geometryRevision();auto result=inner_->queryBatch(q,requests);
            memo_.clear();source_=nullptr;
            if(result && revision==q.geometryRevision() && memo_.remember(requests,result.value,revision))source_=&q;
            return result;
        }
        void originalGeometryFallback() noexcept override {inner_->originalGeometryFallback();}
        void originalGeometryCacheHits(int count) noexcept override {inner_->originalGeometryCacheHits(count);}
    };
}
