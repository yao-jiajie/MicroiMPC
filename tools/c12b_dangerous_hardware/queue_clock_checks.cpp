// Real timestamp replay: no sleeps, model solves or robot connections.
#include "acked_queue_guard.h"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
#include <vector>

using Json=nlohmann::json;
using Guard=c12b_test::AckedQueueGuard;
void require(bool x){if(!x)throw std::runtime_error("nominal queue-clock regression");}
auto stamp(std::int64_t ns){return Guard::Clock::time_point{}+std::chrono::nanoseconds(ns);}

int main(int argc,char** argv)
{
    try
    {
        const auto origin=stamp(0);
        auto time=[](double s){return stamp(std::llround(s*1e9));};
        // Same nominal 58 ms reserve after 1 s, 50 s, 400 s and 900 s.
        // This tests the declared nominal clock model, not a faster cabinet.
        for(int seconds:{1,50,400,900})
        {
            Guard g(.032);g.start(origin);
            const int count=seconds*1000/16+4;
            for(int i=0;i<count;++i)require(g.acknowledge(i,16,time(.001+std::max(0,i-3)*.016)));
            const double now=.001+(count-4)*.016;
            require(std::abs(g.headroom(time(now))-.058)<1e-9);
            require(Guard::availableWorkSeconds(g.headroom(time(now)))==.032);
            require(!g.admit(time(now+.1)).admitted && !g.canSend(time(now+.1)));
            require(g.headroom(time(now+.1))<0); // genuine silence/drain still expires
        }
        for(int fault=0;fault<4;++fault)
        {
            Guard g(.032);g.start(origin);require(g.acknowledge(0,16,time(.001)));
            require(!g.acknowledge(fault==0?0:fault==1?2:1,fault==2?15:16,time(fault==3?.0005:.002)));
            require(!std::isfinite(g.headroom(time(.003))));
        }
        require(Guard::availableWorkSeconds(.060628414)==.032);
        require(Guard::availableWorkSeconds(.004)==0 && Guard::availableWorkSeconds(NAN)==0);
        if(argc==2)
        {
            std::ifstream f(argv[1]);const auto data=Json::parse(f);
            Guard g(.032);g.start(stamp(data.at("origin_ns")));
            std::size_t acked=0;double last_h=0,last_budget=0;
            for(const auto& a:data.at("admissions"))
            {
                const auto now=a.at("time").at("steady_ns").get<std::int64_t>();
                while(acked<data.at("packets").size() &&
                    data.at("packets").at(acked).at("ack_ns").get<std::int64_t>()<=now)
                {
                    const auto& p=data.at("packets").at(acked);
                    require(g.acknowledge(p.at("seq"),p.at("samples"),stamp(p.at("ack_ns"))));++acked;
                }
                last_h=g.headroom(stamp(now));last_budget=Guard::availableWorkSeconds(last_h);
                require(last_budget>=a.at("admitted_work_ms").get<double>()*.001-1e-10);
            }
            require(acked==3163);
            require(std::abs(last_h-.060628414)<1e-9 && last_budget==.032);
            std::cout<<"hardware replay: "<<data.at("admissions").size()<<" admissions, final headroom_ms="
                <<1000*last_h<<", budget_ms="<<1000*last_budget<<'\n';
        }
        std::cout<<"nominal long-stream, real-log, drain and invalid ACK checks passed\n";
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
