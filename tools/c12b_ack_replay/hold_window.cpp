// Static hold only. One C++ writer, one ordered ACK reader; no MPC or MIR.
#include <microi_mpc/transport/agilebot_client.h>
#include <microi_mpc/robot_model/robot_model_adapter.h>
#include <microi_mpc/reference/mir_p2p.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <fstream>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
using Json=nlohmann::json;
using Clock=std::chrono::steady_clock;
using microi_mpc::JointPosition;
using microi_mpc::reference::MirFrame;
using microi_mpc::transport::RealtimeCommand;
#include "comm_support.h"
namespace {
constexpr std::size_t kPackets=63, kPrefill=2, kWindow=3;
constexpr auto kPeriod=std::chrono::milliseconds(16);
constexpr auto kAckBudget=std::chrono::milliseconds(20);
constexpr auto kFirstAckBudget=std::chrono::milliseconds(40);
constexpr auto kMaximumAckAge=std::chrono::milliseconds(52);
struct PacketTrace {
    Clock::time_point begin{},end{},ack_begin{},ack_end{},due{};
    bool sent=false,acked=false;
    double age_ms=0;
    std::string error;
};
struct AckObservation {
    Clock::time_point time{};
    std::string text;
};
struct Shared {
    std::mutex mutex;
    std::condition_variable changed;
    std::size_t sent=0,acked=0,maximum_pending=0;
    bool failed=false;
    bool observer_done=false;
    std::string error;
    std::size_t observation_count=0,duplicates=0,order_mismatches=0;
    std::array<AckObservation,kPackets*4> observations{};
    std::array<PacketTrace,kPackets> packets{};
    void fail(const std::string& why) {
        if(!failed){failed=true;error=why;}
        changed.notify_all();
    }
};

// Called with the state mutex held. This is a bounded hold-only diagnostic,
// not a model of cabinet occupancy or physical execution completion.
Clock::time_point deadlineFor(const Shared& state,std::size_t seq,bool progress) {
    const auto sent=state.packets[seq].end;
    if(!progress)return sent+kAckBudget;
    const auto advance=seq==0?sent+kFirstAckBudget:
        std::max(sent,state.packets[seq-1].ack_end)+kAckBudget;
    return std::min(advance,sent+kMaximumAckAge);
}
}
int main(int argc,char** argv) {
    std::signal(SIGINT,cancel);std::signal(SIGTERM,cancel);
    if(argc<3 || argc>4){std::cerr<<"REQUEST OUTPUT [--validate-only]\n";return 2;}
    const bool validate=argc==4;
    Json result{{"schema","microimpc.c12b-hold-window.v1"},{"passed",false},
        {"tcp_opened",false},{"trajectory_rpc_entered",false},{"trajectory_rpc_exited",false},
        {"stop_requested",false},{"stop_acknowledged",false},{"motion_packets_sent",0},
        {"prefill_packets",kPrefill},{"maximum_unacknowledged_allowed",kWindow},
        {"ack_timeout_ms",20},{"packet_period_ms",16},{"fifo_setting_rpc_attempted",false}};
    Shared state;
    std::unique_ptr<microi_mpc::transport::AgilebotRealtimeClient> client;
    std::thread reader;
    bool entered=false;
    bool progress=false;
    bool observe=false;
    int code=1;
    try {
        std::ifstream input(argv[1]);const auto request=Json::parse(input);
        require(request.at("schema")=="microimpc.agilebot-comm-request.v1" &&
            request.at("operation")=="hold","this entry only permits a static hold");
        require(!request.contains("goal_rad") && !request.contains("controller_cache_frames") &&
            !request.contains("controller_fifo_packets"),"goal/cache overrides are forbidden");
        const std::string ack_policy=request.value("ack_policy",std::string{"packet20"});
        require(ack_policy=="packet20" || ack_policy=="progress20" || ack_policy=="observe","unknown ACK deadline policy");
        progress=ack_policy=="progress20";
        observe=ack_policy=="observe";
        result["ack_policy"]=ack_policy;
        result["ack_gates_sending"]=!observe;
        result["planned_packets"]=kPackets;result["samples_per_packet"]=16;result["sample_period_ms"]=1;
        result["maximum_unacknowledged_allowed"]=observe?Json(nullptr):Json(kWindow);
        result["first_ack_budget_ms"]=observe?Json(nullptr):Json(progress?40:20);
        result["maximum_packet_ack_age_ms"]=observe?Json(nullptr):Json(progress?52:20);
        result["ack_timeout_scope"]=observe?"20 ms receive polling only; ACK age/count never gates sending; fixed 63-packet static hold":
            progress?"20 ms without ordered ACK progress while a packet is pending; first ACK 40 ms; each packet at most 52 ms":"20 ms from each packet send completion";
        const std::string mode=request.at("transport");
        require(mode=="mock" || mode=="agilebot" || mode=="validate","unknown hold transport");
        const bool hardware=mode=="agilebot";
        const auto q=joints(request.at("start_rad"));
        microi_mpc::robot_model::RobotModelAdapter model;
        const auto loaded=model.loadFromUrdf(request.at("urdf"));
        require(bool(loaded),loaded.message);const auto limits=model.jointLimit();
        require(limits.dof==6,"expected bare C12B six-axis model");
        for(int i=0;i<6;++i)require(q[i]>=limits.position_min[i] && q[i]<=limits.position_max[i],"hold outside joint limits");
        // Prepare every packet and all trace storage before cabinet mode.
        std::array<std::vector<RealtimeCommand>,kPackets> packets;
        for(std::size_t seq=0;seq<kPackets;++seq) {
            packets[seq].resize(16);
            for(int i=0;i<16;++i) {
                auto& p=packets[seq][i];p.position=q;p.velocity={};p.acceleration={};
                p.seq=seq;p.time_from_start_s=(16*seq+i)*.001;
                p.last_fragment=seq+1==kPackets && i==15;
            }
        }
        result["hold_position_rad"]=six(q);result["prepared"]=true;
        if(validate){require(mode=="validate","validation transport mismatch");result["validation_only"]=true;code=0;}
        else {
            require(mode!="validate","validate transport cannot stream");
            microi_mpc::transport::AgilebotClientConfig cfg;
            cfg.controller_ip=request.at("controller_ip");cfg.tcp_port=request.at("tcp_port");
            cfg.use_rpc=hardware || request.value("mock_use_rpc",false);
            cfg.rpc_port=request.value("rpc_port",5600);cfg.ack_timeout_s=.020;
            require(hardware?(cfg.controller_ip=="10.27.1.2" && cfg.tcp_port==5604):
                cfg.controller_ip=="127.0.0.1","unexpected trajectory address");
            const bool feedback_start=request.value("command_source",std::string{})=="stationary_servo_feedback_test_only";
            if(hardware || feedback_start)checkFresh(request);
            client=std::make_unique<microi_mpc::transport::AgilebotRealtimeClient>(cfg);
            auto status=client->connect();require(bool(status),status.message);
            if(hardware || feedback_start)checkFresh(request);
            status=client->enterTrajectoryControl();require(bool(status),status.message);
            entered=true;result["tcp_opened"]=true;result["trajectory_rpc_entered"]=cfg.use_rpc;
            reader=std::thread([&] {
                try {
                    if(observe) {
                        std::size_t expected=0;
                        for(;;) {
                            {
                                std::lock_guard<std::mutex> lock(state.mutex);
                                if(state.failed || state.observer_done)return;
                            }
                            // The bounded polling timeout is not an ACK
                            // deadline and never changes packet release times.
                            const auto response=client->receiveObservedAck();
                            const auto ended=Clock::now();
                            std::lock_guard<std::mutex> lock(state.mutex);
                            if(state.failed)return;
                            if(!response && response.code==microi_mpc::ErrorCode::kTimeout)continue;
                            if(state.observation_count==state.observations.size()) {
                                state.fail("too many protocol responses in finite hold diagnostic");return;
                            }
                            state.observations[state.observation_count++]={ended,response?response.value:response.message};
                            if(!response){state.fail("ACK observer: "+response.message);return;}
                            const auto ack=microi_mpc::transport::parseAck(response.value);
                            if(!ack.ok || ack.is_stop || ack.seq>=state.sent || ack.seq+1>=kPackets) {
                                state.fail("unexpected ACK observer response: "+response.value);return;
                            }
                            auto& t=state.packets[ack.seq];
                            if(t.acked){++state.duplicates;continue;}
                            if(ack.seq!=expected)++state.order_mismatches;
                            t.ack_end=ended;t.age_ms=std::chrono::duration<double,std::milli>(ended-t.end).count();
                            t.acked=true;++state.acked;
                            while(expected+1<kPackets && state.packets[expected].acked)++expected;
                            state.changed.notify_all();
                        }
                    }
                    for(std::size_t seq=0;seq+1<kPackets;++seq) {
                        Clock::time_point deadline;
                        {
                            std::unique_lock<std::mutex> lock(state.mutex);
                            state.changed.wait(lock,[&]{return state.failed || state.sent>seq;});
                            if(state.failed)return;
                            deadline=deadlineFor(state,seq,progress);
                            state.packets[seq].ack_begin=Clock::now();
                        }
                        const auto remaining=std::chrono::duration<double>(deadline-Clock::now()).count();
                        const auto ack=client->waitAckWithin(seq,std::min(.052,remaining));
                        const auto ended=Clock::now();
                        std::lock_guard<std::mutex> lock(state.mutex);
                        auto& t=state.packets[seq];t.ack_end=ended;
                        t.age_ms=std::chrono::duration<double,std::milli>(ended-t.end).count();
                        if(!ack || ended>deadline) {
                            t.error=ack?"data ACK deadline expired":ack.message;
                            state.fail("ACK seq="+std::to_string(seq)+": "+t.error);return;
                        }
                        t.acked=true;++state.acked;state.changed.notify_all();
                    }
                } catch(const std::exception& e) {
                    std::lock_guard<std::mutex> lock(state.mutex);state.fail(e.what());
                }
            });
            Clock::time_point epoch{};
            for(std::size_t seq=0;seq<kPackets;++seq) {
                Clock::time_point due;
                {
                    std::unique_lock<std::mutex> lock(state.mutex);
                    due=seq<kPrefill?Clock::now():epoch+kPeriod*static_cast<long>(seq-1);
                    for(;;) {
                        require(!cancelled,"cancelled");
                        if(state.failed)throw std::runtime_error(state.error);
                        const auto now=Clock::now();
                        if(seq==1)require(now<state.packets[0].end+kPeriod,"startup prefill missed a full packet duration");
                        const auto deadline=!observe && state.sent>state.acked?deadlineFor(state,state.acked,progress):
                            now+std::chrono::seconds(1);
                        require(observe || now<deadline,"ACK seq="+std::to_string(state.acked)+
                            (progress?": ordered ACK progress/maximum age deadline expired":": unacknowledged packet exceeded 20 ms"));
                        require(seq<kPrefill || now<due+kPeriod,"missed a complete send slot; no catch-up burst");
                        if(now>=due && (observe || state.sent-state.acked<kWindow))break;
                        state.changed.wait_until(lock,std::min({due>now?due:due+kPeriod,deadline,now+std::chrono::milliseconds(2)}));
                    }
                    // Serialize admission/publication with failure updates.
                    // The ACK socket still receives concurrently; only trace
                    // publication may wait for this bounded write to finish.
                    const auto before=Clock::now();
                    status=client->sendSegment(packets[seq]);const auto after=Clock::now();
                    auto& t=state.packets[seq];t.begin=before;t.end=after;t.due=due;t.sent=bool(status);
                    if(!status){state.fail(status.message);throw std::runtime_error(status.message);}
                    ++state.sent;
                    const auto pending=(observe?std::min(state.sent,kPackets-1):state.sent)-state.acked;
                    state.maximum_pending=std::max(state.maximum_pending,pending);
                    if(seq==1)epoch=before;
                    state.changed.notify_all();
                }
            }
            result["data_stream_completed"]=true;
            if(!observe)reader.join();
            {std::lock_guard<std::mutex> lock(state.mutex);require(!state.failed,state.error);}
            // Retain the successful baseline's conservative whole-duration
            // drain estimate. ACK is not a physical execution certificate.
            const auto end=Clock::now()+std::chrono::milliseconds(kPackets*16+250);
            while(Clock::now()<end){
                require(!cancelled,"cancelled during drain");
                {std::lock_guard<std::mutex> lock(state.mutex);require(!state.failed,state.error);}
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            if(observe) {
                {std::lock_guard<std::mutex> lock(state.mutex);state.observer_done=true;state.changed.notify_all();}
                reader.join();
                {std::lock_guard<std::mutex> lock(state.mutex);require(!state.failed,state.error);}
            }
            status=client->exitTrajectoryControl();entered=false;
            result["trajectory_rpc_exited"]=cfg.use_rpc && bool(status);require(bool(status),status.message);
            const bool coverage=state.acked+1==kPackets;
            result["ack_supervision_passed"]=coverage && state.duplicates==0 && state.order_mismatches==0;
            result["passed"]=result["ack_supervision_passed"];code=result["passed"]==true?0:1;
            if(code)result["error"]="finite static stream ended; ACK coverage/order incomplete (no retransmission)";
        }
    } catch(const std::exception& e) {
        {std::lock_guard<std::mutex> lock(state.mutex);state.observer_done=true;state.fail(e.what());}
        if(reader.joinable())reader.join();
        result["error"]=e.what();
        if(entered && client) {
            result["stop_requested"]=true;const auto stopped=client->sendStop();
            result["stop_acknowledged"]=bool(stopped);result["stop_error"]=stopped.message;
            const auto exited=client->exitTrajectoryControl();entered=false;
            result["trajectory_rpc_exited"]=client->config().use_rpc && bool(exited);
        }
        code=cancelled?130:1;
    }
    if(client)static_cast<void>(client->disconnect());
    result["sent_packets"]=state.sent;result["acknowledged_packets"]=state.acked;
    result["data_stream_completed"]=state.sent==kPackets;
    result["duplicate_ack_count"]=state.duplicates;result["ack_order_mismatch_count"]=state.order_mismatches;
    result["maximum_unacknowledged_packets"]=state.maximum_pending;
    double max_ack=0,max_lateness=0;
    std::size_t over20=0;
    Json trace=Json::array(),missing=Json::array(),messages=Json::array();
    const auto origin=state.sent?state.packets[0].begin:Clock::time_point{};
    for(std::size_t i=0;i<state.sent;++i) {
        const auto& t=state.packets[i];trace.push_back({{"seq",i},{"acked",t.acked},{"ack_age_ms",t.age_ms},{"error",t.error},
            {"send_ms",std::chrono::duration<double,std::milli>(t.begin-origin).count()},
            {"send_end_ms",std::chrono::duration<double,std::milli>(t.end-origin).count()}});
        if(t.acked){max_ack=std::max(max_ack,t.age_ms);if(t.age_ms>20)++over20;}
        else if(i+1<kPackets)missing.push_back(i);
        if(i>=kPrefill)max_lateness=std::max(max_lateness,std::chrono::duration<double,std::milli>(t.begin-t.due).count());
    }
    result["maximum_successful_ack_age_ms"]=max_ack;
    result["ack_over_20ms"]=over20;result["missing_data_ack_sequences"]=missing;
    for(std::size_t i=0;i<state.observation_count;++i)messages.push_back({
        {"receive_ms",std::chrono::duration<double,std::milli>(state.observations[i].time-origin).count()},
        {"response",state.observations[i].text}});
    result["maximum_send_lateness_ms"]=max_lateness;
    if(state.sent>=2)result["startup_packet_gap_ms"]=std::chrono::duration<double,std::milli>(state.packets[1].begin-state.packets[0].begin).count();
    std::ofstream(std::string(argv[2])+"/packet_timing.json")<<trace.dump(2)<<'\n';
    std::ofstream(std::string(argv[2])+"/ack_observations.json")<<messages.dump(2)<<'\n';
    std::ofstream(std::string(argv[2])+"/result.json")<<result.dump(2)<<'\n';
    std::cout<<result.dump(2)<<'\n';return code;
}
