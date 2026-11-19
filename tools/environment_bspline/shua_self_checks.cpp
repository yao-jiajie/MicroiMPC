#include "shua_self_collision.h"
#include "experimental_bspline_provider.h"
#include "self_pair_key.h"
#include <mora/common/logger_helper.h>
#include <fstream>

#include <iostream>
#include <limits>

using namespace microi_mpc;
using experiment::ShuaSelfCollision;
using Json = nlohmann::json;

int main(int argc, char** argv)
{
    try
    {
        for (int a = 0; a < 7; ++a) for (int b = a + 1; b < 7; ++b)
        {
            const auto old = "self/link" + std::to_string(a) + "/link" + std::to_string(b);
            const auto compact = experiment::selfPairKey(a,b,true);
            if (experiment::selfPairKey(a,b,false) != old || compact.size() != 8 ||
                experiment::canonicalSelfPairKey(compact) != old)
                throw std::runtime_error("self identity encoding changed an ordered body pair");
        }
        for (const auto* unrelated : {"sphere/0", "self/7/8", "self/2/1", "self/link1/link2", "self/0/2/extra"})
            if (experiment::canonicalSelfPairKey(unrelated) != unrelated)
                throw std::runtime_error("self key canonicalization accepted an unrelated identity");
        if (argc < 2 || argc > 3) throw std::runtime_error("usage: shua_self_checks SCENE_DIRECTORY [PROVIDER_REQUEST_JSON]");
        mora::SetLoggerLevel(mora::LogLevel::kSilence);
        collision::SceneLoaderOptions options;
        options.load_flange_tools = false;
        auto loaded = collision::SceneLoader::load(argv[1], 0, options);
        if (!loaded) throw std::runtime_error(loaded.message);
        Json model{{"bodies", Json::array()}};
        int id = 0;
        for (int link = 0; link < 7; ++link)
        {
            Json body{{"id", link ? "link" + std::to_string(link) : "base_link"}, {"spheres", Json::array()}};
            body["spheres"].push_back({{"id", id++}, {"center_m", {0., 0., 0.}}, {"radius_m", .01}});
            if (link == 3)
                body["spheres"].push_back({{"id", id++}, {"center_m", {0., .05, 0.}}, {"radius_m", .01}});
            model["bodies"].push_back(body);
        }
        model["sphere_count"] = id;
        int configurations=0;
        for (bool shared : {false, true})
        for (bool minimum : {false,true})
        for (bool optimized : {false,true})
        for (bool rigid : {false,true})
        for (bool tight : {false,true})
        for (bool near : {false,true})
        {
        if(minimum && !shared)continue;
        if(optimized && !minimum)continue;
        if(rigid && !minimum)continue;
        if(tight && !rigid)continue;
        if(near && !rigid)continue;
        ++configurations;
        ShuaSelfCollision query(model, shared,minimum,optimized,optimized,optimized,rigid);
        query.sphere_bounds.tight=tight;
        query.sphere_bounds.near_first=near;
        query.initialize(loaded.value);
        if (query.pairCount() != 12) throw std::runtime_error("source pair rules changed");
        std::array<mora::SE3, 7> poses;
        for (int link = 0; link < 7; ++link)
        {
            poses[link] = mora::SE3::Identity();
            poses[link].translation()[0] = .2 * link;
        }
        poses[3].translation()[0] = .1;
        const auto find = [&](const auto& results) -> ShuaSelfCollision::Witness {
            if (results.size() != 12) throw std::runtime_error("a link-pair minimum disappeared");
            for (const auto& result : results) if (result.link_a == 0 && result.link_b == 3) return result;
            throw std::runtime_error("base/link3 pair missing");
        };
        auto first = find(query.query(poses));
        if (first.sphere_b != 3 || std::abs(first.distance - (.08 - ShuaSelfCollision::kDistanceGuardM)) > 1e-12)
            throw std::runtime_error("separated sphere distance or witness incorrect");
        poses[3].translation()[1] = -.05;
        auto second = find(query.query(poses));
        if (second.sphere_b != 4 || std::abs(first.distance - second.distance) > 1e-12)
            throw std::runtime_error("nearest sphere did not update at the new pose");
        poses[3].translation() = Eigen::Vector3d(.015, 0, 0);
        auto penetrating = find(query.query(poses));
        if (std::abs(penetrating.distance - (-.005 - ShuaSelfCollision::kDistanceGuardM)) > 1e-12 ||
            (penetrating.normal - Eigen::Vector3d(-1, 0, 0)).norm() > 1e-12)
            throw std::runtime_error("overlap distance or separating direction incorrect");
        const auto must_reject = [&] {
            bool rejected = false;
            try { query.query(poses); } catch (const std::exception&) { rejected = true; }
            if (!rejected) throw std::runtime_error("invalid geometry was accepted");
        };
        poses[3].translation().setZero();
        must_reject();
        poses[3].translation()[0] = std::numeric_limits<double>::quiet_NaN();
        must_reject();
        poses[3].translation()[0] = 2.1;
        must_reject();
        if(rigid)
        {
            for(double separation:{.015,.02098,.021,.02101,.02102,.0211,.04})
            {
                poses[3].translation()=Eigen::Vector3d(separation,0,0);
                const double exact=query.minimum(poses);
                const double bounded=query.minimum(poses,nullptr,true);
                if((exact-.001>=-1e-5)!=(bounded-.001>=-1e-5))
                    throw std::runtime_error("self validation threshold changed boundary acceptance");
                if(bounded>exact+ShuaSelfCollision::kDistanceGuardM)
                    throw std::runtime_error("self validation threshold exceeded physical distance allowance");
                if(exact<=.001 && bounded!=exact)
                    throw std::runtime_error("unsafe self distance lost its exact reduction");
            }
            poses[3].translation()[0]=2.1;
            bool rejected=false;
            try { query.minimum(poses,nullptr,true); } catch(const std::exception&){rejected=true;}
            if(!rejected)throw std::runtime_error("self threshold hid invalid geometry");
        }
        if(shared)
        {
            poses[3].translation()=Eigen::Vector3d(.1,0,0);
            std::vector<Eigen::Vector3d> moving;
            for(int link=1;link<7;++link)
                for(const auto& ball:model["bodies"][link]["spheres"])
                {
                    const auto xyz=ball["center_m"].get<std::array<double,3>>();
                    moving.push_back(poses[link]*Eigen::Vector3d(xyz[0],xyz[1],xyz[2]));
                }
            const auto baseline=query.query(poses,&moving);
            const auto minimum_before=query.minimum(poses,&moving);
            query.fused_centers=true;
            const auto fused=query.query(poses,&moving);
            if(query.minimum(poses,&moving)!=minimum_before || fused.size()!=baseline.size())
                throw std::runtime_error("fused center minimum/inventory changed");
            for(std::size_t i=0;i<fused.size();++i)
                if(fused[i].distance!=baseline[i].distance || fused[i].sphere_a!=baseline[i].sphere_a ||
                   fused[i].sphere_b!=baseline[i].sphere_b || fused[i].normal!=baseline[i].normal)
                    throw std::runtime_error("fused center witness changed");
            for(double invalid:{std::numeric_limits<double>::quiet_NaN(),
                                std::numeric_limits<double>::infinity(),2.1})
                for(int axis=0;axis<3;++axis)
                {
                    const auto saved=moving.back()[axis];moving.back()[axis]=invalid;
                    bool rejected=false;
                    try{query.query(poses,&moving);}catch(const std::exception&){rejected=true;}
                    moving.back()[axis]=saved;
                    if(!rejected || query.minimum(poses,&moving)!=minimum_before)
                        throw std::runtime_error("fused invalid center rejection/recovery failed");
                }
            // A subsequent owned placement must not read the borrowed vector.
            moving.clear();
            if(query.minimum(poses)!=minimum_before)
                throw std::runtime_error("borrowed center lifetime leaked into owned placement");
        }
        }
        if(argc==3)
        {
            Json request;std::ifstream(argv[2])>>request;
            if(request.contains("provider"))
            {
                auto config=request.at("provider");config.update(request.at("overrides"));request=std::move(config);
            }
            if(!request.value("batch_snapshot_check",false) || !request.value("kinematics_only",false))
                throw std::runtime_error("failure checks require the selected rigid/batched configuration");
            collision::CollisionQuery original;collision::CollisionQuery::Config config;
            config.safe_distance_m=request.at("safe_distance_m");config.max_rows=config.max_rows_per_group=4096;
            auto ready=original.initialize(loaded.value,config);if(!ready)throw std::runtime_error(ready.message);
            experiment::BsplineProvider provider(request);
            std::vector<std::vector<cbf::CbfRow>> rows(32);
            JointPosition q{},radius{};for(int i=0;i<6;++i)q[i]=request.at("start")[i];
            std::vector<collision::PredictionGeometryRequest> jobs;
            for(std::size_t i=0;i<rows.size();++i)jobs.push_back({q,radius,&rows[i],bool(i%2),nullptr});
            // A hold-only prepare can query one scheduled pose without ever
            // submitting a batch. Its pool must already exist when motion starts.
            const auto hold = provider.queryWithClearance(original, jobs.front());
            if (!hold) throw std::runtime_error(hold.message);
            const auto expected_workers = request.value("query_workers", 1);
            const auto initialized = provider.statistics();
            if (expected_workers > 1 &&
                (initialized.at("initialized_query_workers") != expected_workers ||
                 initialized.at("query_pool_initializations") != 1))
                throw std::runtime_error("stationary preparation did not initialize query workers");
            provider.resetStatistics();
            const bool motion=request.value("self_motion_certificate",false) ||
                              request.value("environment_motion_certificate",false);
            const auto same_value=[&](double a,double b){
                // Logical and serial queries may use different valid anchors.
                // Positive bounds differ; uncertain/negative minima stay exact.
                return std::abs(a-b)<=1e-12 || (motion && a>0 && b>0);
            };
            const auto same_minima=[&](const auto& a,const auto& b){
                if(a.size()!=b.size())return false;
                for(std::size_t i=0;i<a.size();++i)if(!same_value(a[i],b[i]))return false;
                return true;
            };
            const auto valid=[&]{auto result=provider.queryBatch(original,jobs);
                if(!result || result.value.size()!=jobs.size())throw std::runtime_error("valid batch/recovery failed");
                return result.value;};
            if(motion)
            {
                for(auto& job:jobs)job.clearance_only=false;
                valid();
                for(std::size_t i=0;i<jobs.size();++i)jobs[i].clearance_only=bool(i%2);
            }
            const auto first=valid();
            if (provider.statistics().at("query_pool_initializations") !=
                initialized.at("query_pool_initializations"))
                throw std::runtime_error("moving batch recreated the prepared query pool");
            // Mixed thresholds on identical poses exercise per-worker radius
            // changes and ensure neither batch scheduling nor the global
            // environment/self minimum can reuse the wrong physical threshold.
            for(std::size_t i=0;i<jobs.size();++i)
                jobs[i].environment_clearance_reduction_m=.010*(i%5)/4;
            const auto scheduled=valid();
            std::vector<cbf::CbfRow> serial_rows,full_rows;
            auto full=provider.query(original,q,radius,full_rows);
            if(!full)throw std::runtime_error(full.message);
            for(std::size_t i=0;i<jobs.size();++i)
            {
                auto serial=jobs[i];serial.rows=&serial_rows;
                const auto found=provider.queryWithClearance(original,serial);
                if(!found || !same_value(found.value,scheduled[i]))
                    throw std::runtime_error("scheduled serial/batch minimum differs");
                if(!serial.clearance_only)
                    for(const auto& row:serial_rows)
                        for(const auto& before:full_rows)
                            if(row.pair_key==before.pair_key &&
                                std::abs(row.h-before.h-(row.is_self_collision?0:serial.environment_clearance_reduction_m))>1e-12)
                                throw std::runtime_error("scheduled row changed self clearance or environment offset");
            }
            jobs[7].environment_clearance_reduction_m=std::numeric_limits<double>::quiet_NaN();
            if(provider.queryBatch(original,jobs))throw std::runtime_error("invalid scheduled clearance accepted");
            for(auto& job:jobs)job.environment_clearance_reduction_m=0;
            if(!same_minima(valid(),first))throw std::runtime_error("scheduled batch changed later full-clearance query");
            jobs[7].anchor[0]=std::numeric_limits<double>::quiet_NaN();
            if(provider.queryBatch(original,jobs))throw std::runtime_error("nonfinite batch accepted");
            jobs[7].anchor=q;if(!same_minima(valid(),first))throw std::runtime_error("failed batch changed next query");
            std::vector<std::string> unknown{"unknown/sphere"};jobs[9].required_pairs=&unknown;
            if(provider.queryBatch(original,jobs))throw std::runtime_error("unknown identity accepted");
            jobs[9].required_pairs=nullptr;if(!same_minima(valid(),first))throw std::runtime_error("identity error leaked into next batch");
            Json manifest;std::ifstream(request.at("manifest").get<std::string>())>>manifest;
            auto objects=original.scene().env->GetAllObjects();
            const auto name=manifest.at("objects").at(0).at("name").get<std::string>();
            const auto object=std::find_if(objects.begin(),objects.end(),[&](const auto& o){return o->GetName()==name;});
            if(object==objects.end())throw std::runtime_error("snapshot fixture object missing");
            const auto saved=(*object)->GetTransform();auto moved=saved;moved.translation()[0]+=.001;
            (*object)->SetTransform(moved);
            if(provider.queryBatch(original,jobs))throw std::runtime_error("batch snapshot mutation accepted");
            if(provider.query(original,q,radius,rows[0]))throw std::runtime_error("single query snapshot mutation accepted");
            (*object)->SetTransform(saved);if(!same_minima(valid(),first))throw std::runtime_error("snapshot rejection did not recover");
            (*object)->SetCollidable(false);
            if(provider.queryBatch(original,jobs))throw std::runtime_error("disabled snapshot object accepted");
            (*object)->SetCollidable(true);if(!same_minima(valid(),first))throw std::runtime_error("collidability rejection did not recover");
            if(request.value("self_motion_certificate",false) && provider.statistics().at("self_motion_hits")==0)
                throw std::runtime_error("motion certificate was not exercised");
            if(request.value("environment_motion_certificate",false) && provider.statistics().at("environment_motion_links")==0)
                throw std::runtime_error("environment motion bound was not exercised");
            if(provider.statistics().at("worker_full_scene_queries")!=0)throw std::runtime_error("unexpected MORA environment fallback");
            std::cout<<"Batch nonfinite/identity failures and current snapshot transform/collidability rejection recover exactly\n";
        }
        std::cout << Json{{"passed", true}, {"configurations", configurations}, {"enabled_pairs", 12},
                          {"scope", "pair coverage, signed overlap, changing witnesses, degenerate/nonfinite/out-of-range rejection"}}.dump(2) << '\n';
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
