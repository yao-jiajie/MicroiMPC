// Offline target design. No transport, reference changes or executable motion.
#include "experimental_bspline_provider.h"
#include "target_sequence_config.h"
#include <Eigen/Geometry>
#include <fstream>
#include <iostream>
#include <cmath>
using namespace microi_mpc;
using Json=nlohmann::json;
template<class T> T checked(Result<T> r) {if(!r)throw std::runtime_error(r.message);return std::move(r.value);}
void checked(Result<void> r) {if(!r)throw std::runtime_error(r.message);}
Json finiteJson(double v) {return std::isfinite(v)?Json(v):Json(nullptr);}
int main(int argc,char** argv)
{
    try
    {
        if(argc!=3)throw std::runtime_error("inspect_layout request.json output.json");
        std::ifstream f(argv[1]);Json request=Json::parse(f);
        if(request.value("robot_transport",std::string{})!="disabled" || request.contains("controller_ip"))
            throw std::runtime_error("offline-only inspector");
        auto config=experiment::targetSequenceConfig(request);
        // Measure the original signed distance beyond the 30 mm safety band.
        config.collision.activation_distance_m=.3;
        config.collision.self_activation_distance_m=.05;
        collision::SceneLoaderOptions options;options.load_flange_tools=false;
        collision::CollisionQuery query;
        checked(query.initialize(checked(collision::SceneLoader::load(request.at("scene_dir"),0,options)),config.collision));
        robot_model::RobotModelAdapter model;checked(model.loadFromUrdf(request.at("arm_urdf")));
        const auto limits=model.jointLimit();
        const auto robot=query.scene().robot;
        experiment::BsplineProvider provider(request);
        Json result={{"robot_transport_opened",false},{"targets",Json::array()}};
        for(const auto& target:request.at("targets"))
        {
            Json out={{"name",target.at("name")}};
            try
            {
                mora::JointArray joints(6);JointPosition q{};
                for(int j=0;j<6;++j)joints[j]=target.at("position").at(j).get<double>();
                if(target.contains("ik_world_position"))
                {
                    auto pose=robot->GetUserFrame()*robot->ComputeFK(joints);
                    for(int i=0;i<3;++i)pose.translation()[i]=target.at("ik_world_position").at(i).get<double>();
                    if(target.contains("ik_world_rotation"))
                        for(int i=0;i<3;++i)for(int j=0;j<3;++j)
                            pose.linear()(i,j)=target.at("ik_world_rotation").at(i).at(j).get<double>();
                    mora::JointArray solution;
                    const auto status=robot->ComputeIK(robot->GetUserFrame().inverse()*pose,joints,&solution);
                    out["ik_status"]=static_cast<unsigned>(status);
                    if(status!=mora::IKStatus::kSuccess || solution.size()!=6 || !solution.allFinite())
                        throw std::runtime_error("MORA pose IK failed");
                    const auto actual=robot->GetUserFrame()*robot->ComputeFK(solution);
                    out["ik_position_error_m"]=(actual.translation()-pose.translation()).norm();
                    out["ik_rotation_error_rad"]=Eigen::AngleAxisd(actual.linear()*pose.linear().transpose()).angle();
                    if(out["ik_position_error_m"].get<double>()>1e-4 || out["ik_rotation_error_rad"].get<double>()>1e-3)
                        throw std::runtime_error("MORA pose IK/FK mismatch");
                    joints=solution;
                }
                for(int j=0;j<6;++j)
                {
                    q[j]=joints[j];
                    if(!std::isfinite(q[j]) || q[j]<limits.position_min[j] || q[j]>limits.position_max[j])
                        throw std::runtime_error("joint position outside physical limits");
                }
                if(target.contains("calibration"))
                {
                    const auto& c=target.at("calibration");
                    const int axis=c.at("axis");const double desired=c.at("distance_m");
                    double low=c.at("low_rad"),high=c.at("high_rad");
                    if(axis<0 || axis>=6 || !std::isfinite(desired) ||
                        low<limits.position_min[axis] || high>limits.position_max[axis] || !(low<high))
                        throw std::runtime_error("invalid offline calibration bracket");
                    auto distance=[&](double x)
                    {
                        auto candidate=q;candidate[axis]=x;
                        std::vector<collision::ContactRow> rows;checked(query.query(candidate,rows,false));
                        if(query.coverageTruncated())throw std::runtime_error("calibration coverage truncated");
                        double h=INFINITY;for(const auto& row:rows)if(!row.is_self_collision)h=std::min(h,row.h);
                        if(!std::isfinite(h))throw std::runtime_error("calibration missing original distance");
                        return h+config.collision.safe_distance_m;
                    };
                    const bool low_safe=distance(low)>=desired;
                    if(low_safe==(distance(high)>=desired))throw std::runtime_error("calibration does not bracket requested distance");
                    for(int k=0;k<24;++k)
                    {
                        const double mid=(low+high)/2;
                        if((distance(mid)>=desired)==low_safe)low=mid;else high=mid;
                    }
                    q[axis]=low_safe?low:high;joints[axis]=q[axis];
                    out["calibration"]=c;
                }
                out["position"]=std::vector<double>(q.begin(),q.begin()+6);
                const auto pose=robot->GetUserFrame()*robot->ComputeFK(joints);
                out["world_tcp_m"]={pose.translation().x(),pose.translation().y(),pose.translation().z()};
                Json rotation=Json::array();
                for(int i=0;i<3;++i)rotation.push_back({pose.linear()(i,0),pose.linear()(i,1),pose.linear()(i,2)});
                out["world_rotation"]=rotation;
                std::vector<cbf::CbfRow> model_rows;
                auto h=provider.queryClearance(query,q,model_rows);
                out["model_h_m"]=h?finiteJson(h.value):Json(nullptr);
                out["model_error"]=h?"":h.message;
                std::vector<collision::ContactRow> rows;checked(query.query(q,rows,false));
                if(query.coverageTruncated())throw std::runtime_error("original query truncated");
                double env=INFINITY,self=INFINITY;std::string pair;
                for(const auto& row:rows)
                    if(row.is_self_collision)self=std::min(self,row.h);
                    else if(row.h<env){env=row.h;pair=row.pair_key;}
                out["original_environment_distance_m"]=finiteJson(env+config.collision.safe_distance_m);
                out["original_self_h_m"]=finiteJson(self);
                out["original_environment_pair"]=pair;
                out["error"]="";
            }
            catch(const std::exception& e){out["error"]=e.what();}
            result["targets"].push_back(out);
        }
        std::ofstream output(argv[2]);output<<result.dump(2)<<'\n';
        if(!output.good())throw std::runtime_error("cannot write output");
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
