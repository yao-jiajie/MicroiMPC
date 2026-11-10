// Same-input provider benchmark. No QP, reference generator or original MORA
// audit is timed. All requested distances, witness identities and gradients
// are compared after the synchronous worker batches complete.
#include "experimental_bspline_provider.h"
#include <mora/common/logger_helper.h>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace microi_mpc;
using Json = nlohmann::json;
template<class T> T checked(Result<T> r) { if(!r) throw std::runtime_error(r.message); return std::move(r.value); }
int main(int argc,char** argv)
{
    try
    {
        mora::SetLoggerLevel(mora::LogLevel::kSilence);
        if(argc!=2) throw std::invalid_argument("usage: query_replay request.json");
        Json request; std::ifstream(argv[1])>>request;
        auto base=request.at("provider"); base.erase("capture_query_batches");
        auto optimized=base; optimized.update(request.at("overrides"));
        collision::SceneLoaderOptions options; options.load_flange_tools=false;
        collision::CollisionQuery original;
        collision::CollisionQuery::Config config;
        config.safe_distance_m=base.at("safe_distance_m");
        config.activation_distance_m=.060; config.self_activation_distance_m=.020;
        config.max_rows=config.max_rows_per_group=4096;
        const auto initialized=original.initialize(checked(collision::SceneLoader::load(base.at("scene_dir"),0,options)),config);
        if(!initialized) throw std::runtime_error(initialized.message);
        experiment::BsplineProvider providers[2]{experiment::BsplineProvider(base),experiment::BsplineProvider(optimized)};
        double max_h_error=0,max_gradient_error=0;
        std::size_t mismatches=0,poses=0,batches=0,clearances=0,rows_compared=0;
        Json timings=Json::array();
        const int repeats=request.value("repeats",3);
        if(repeats<1||repeats>20) throw std::invalid_argument("invalid repeats");
        for(int repeat=-1;repeat<repeats;++repeat)
        {
            std::ifstream data(request.at("capture").get<std::string>(),std::ios::binary);
            char magic[8]; data.read(magic,8);
            if(!data || std::memcmp(magic,"MPCQRY01",8)) throw std::runtime_error("invalid query capture");
            std::vector<double> elapsed[2];
            std::size_t batch_index=0;
            for(;;)
            {
                std::uint64_t bytes=0; data.read(reinterpret_cast<char*>(&bytes),sizeof(bytes));
                if(data.eof() && data.gcount()==0) break;
                if(!data||bytes>16777216||!bytes) throw std::runtime_error("invalid query batch length");
                std::vector<std::uint8_t> encoded(bytes);
                if(!data.read(reinterpret_cast<char*>(encoded.data()),bytes)) throw std::runtime_error("truncated query capture");
                const auto saved=Json::from_msgpack(encoded);
                if(!saved.is_array()||saved.empty()||saved.size()>4096)throw std::runtime_error("invalid captured batch");
                std::vector<std::vector<cbf::CbfRow>> rows[2];
                rows[0].resize(saved.size()); rows[1].resize(saved.size());
                std::vector<std::vector<std::string>> required(saved.size());
                std::vector<collision::PredictionGeometryRequest> jobs[2];
                for(std::size_t i=0;i<saved.size();++i)
                {
                    const auto& s=saved[i]; JointPosition q{},radius{};
                    if(s.at("q").size()!=6||s.at("radius").size()!=6)throw std::runtime_error("invalid captured joint dimensions");
                    for(int j=0;j<6;++j) {q[j]=s.at("q")[j];radius[j]=s.at("radius")[j];}
                    required[i]=s.at("required").get<std::vector<std::string>>();
                    for(int p=0;p<2;++p) jobs[p].push_back({q,radius,&rows[p][i],s.at("clearance_only"),&required[i],
                        s.value("environment_clearance_reduction_m",0.0)});
                }
                std::vector<double> minima[2];
                const int first=(batch_index+std::max(0,repeat))%2;
                for(int k=0;k<2;++k)
                {
                    const int p=(first+k)%2;
                    const auto start=std::chrono::steady_clock::now();
                    minima[p]=checked(providers[p].queryBatch(original,jobs[p]));
                    elapsed[p].push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());
                }
                for(std::size_t i=0;i<saved.size();++i)
                {
                    if(!std::isfinite(minima[0][i])||!std::isfinite(minima[1][i]))throw std::runtime_error("nonfinite replay minimum");
                    max_h_error=std::max(max_h_error,std::abs(minima[0][i]-minima[1][i]));
                    if(rows[0][i].size()!=rows[1][i].size()) throw std::runtime_error("row count mismatch");
                    for(std::size_t j=0;j<rows[0][i].size();++j)
                    {
                        const auto& a=rows[0][i][j]; const auto& b=rows[1][i][j];
                        if(!std::isfinite(a.h)||!std::isfinite(b.h))throw std::runtime_error("nonfinite replay row");
                        for(int d=0;d<6;++d)if(!std::isfinite(a.grad[d])||!std::isfinite(b.grad[d]))throw std::runtime_error("nonfinite replay gradient");
                        if(a.pair_key!=b.pair_key || a.active!=b.active || a.is_self_collision!=b.is_self_collision) ++mismatches;
                        max_h_error=std::max(max_h_error,std::abs(a.h-b.h));
                        max_gradient_error=std::max(max_gradient_error,jointMaxAbsDiff(a.grad,b.grad));
                        ++rows_compared;
                    }
                }
                if(repeat>=0) {poses+=saved.size();++batches;for(const auto& s:saved) clearances+=s.at("clearance_only").get<bool>();}
                ++batch_index;
                if(repeat<0 && batch_index==request.value("warmup_batches",100)) break;
                if(request.value("maximum_batches",0)>0 && batch_index==request.at("maximum_batches").get<std::size_t>()) break;
            }
            if(repeat<0) {providers[0].resetStatistics();providers[1].resetStatistics();continue;}
            const auto stats=[](std::vector<double> values){
                double sum=0;for(double v:values)sum+=v;std::sort(values.begin(),values.end());
                if(values.empty())throw std::runtime_error("empty replay");
                return Json{{"total_ms",sum},{"mean_batch_ms",sum/values.size()},{"p95_batch_ms",values[std::size_t(.95*(values.size()-1))]},
                            {"p99_batch_ms",values[std::size_t(.99*(values.size()-1))]},{"max_batch_ms",values.back()}};};
            timings.push_back({{"repeat",repeat},{"baseline",stats(elapsed[0])},{"optimized",stats(elapsed[1])}});
            std::cout<<timings.back().dump()<<std::endl;
        }
        Json report{{"scope","identical captured provider batches including FK/Jacobians, complete environment/self distance queries and pool wait; excludes QP/capture I/O/parity comparisons"},
                    {"request",request},{"poses",poses},{"batches",batches},{"clearance_poses",clearances},{"rows_compared",rows_compared},
                    {"identity_mismatches",mismatches},{"max_clearance_error_m",max_h_error},{"max_gradient_error",max_gradient_error},
                    {"timings",timings},{"baseline_provider",providers[0].statistics()},{"optimized_provider",providers[1].statistics()}};
        std::ofstream(request.at("output_json").get<std::string>())<<report.dump(2)<<'\n';
        if(mismatches||max_h_error>1e-12||max_gradient_error>1e-12) throw std::runtime_error("query parity failed");
        return 0;
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
