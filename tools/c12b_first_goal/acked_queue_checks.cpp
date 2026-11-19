#include "acked_queue_guard.h"
#include <array>
#include <iostream>

int main()
{
    using Guard=c12b_test::AckedQueueGuard;
    const auto origin=Guard::Clock::time_point{};
    auto time=[&](double seconds){return origin+std::chrono::duration_cast<Guard::Clock::duration>(std::chrono::duration<double>(seconds));};
    auto check=[](bool value){if(!value)throw std::runtime_error("ACKed queue guard regression");};
    try
    {
        check(std::abs(Guard::availableWorkSeconds(.030)-.0265)<1e-15);
        check(std::abs(Guard::availableWorkSeconds(.018)-.0145)<1e-15);
        check(Guard::availableWorkSeconds(.100)==.032);
        check(Guard::availableWorkSeconds(.004)==0);
        check(Guard::availableWorkSeconds(NAN)==0 && Guard::availableWorkSeconds(INFINITY)==0);
        for(double cap:{0.,.015,.081,double(NAN),double(INFINITY)})
        {bool rejected=false;try{Guard g(cap);}catch(...){rejected=true;}check(rejected);}
        Guard g(.064);check(!g.admit(time(0)).admitted);g.start(origin);
        // Sent but unacknowledged data cannot buy time. Neither can a final
        // fragment, since its ACK never enters this accounting method.
        check(!g.admit(time(.001)).admitted);
        for(std::uint32_t seq=0;seq<8;++seq)check(g.acknowledge(seq,16,time(.001)));
        check(g.acknowledgedSamples()==128);
        check(g.admit(time(.001)).admitted);
        check(!g.admit(time(.040)).admitted); // reserve is consumed by host time
        check(g.canSend(time(.090)) && !g.canSend(time(.100)));
        g.invalidate();check(!g.admit(time(.001)).admitted && !g.canSend(time(.001)));
        for(int fault=0;fault<4;++fault)
        {
            Guard bad(.032);bad.start(origin);check(bad.acknowledge(0,16,time(.010)));
            check(!bad.acknowledge(fault==0?0:fault==1?2:1,fault==2?15:16,time(fault==3?.009:.011)));
            check(bad.acknowledgedSamples()==16 && !bad.admit(time(.011)).admitted);
        }
        // Replay the 20261118_182608_308391 cabinet ACK/admission stamps
        // relative to the first write. No host sleeps or simulated timing.
        // The same 71.373 ms estimate admits 32+25 ms, but rejects 48+25 ms.
        Guard restored(.032), prior(.048);restored.start(origin);prior.start(origin);
        const std::array<std::int64_t,12> ack_ns{{2891873,8774088,13708944,19211818,
            22956721,29788811,35562712,45414615,65851312,76719350,95308932,115510022}};
        const std::array<std::int64_t,5> admission_ns{{45414751,65858254,76721779,95310977,115511702}};
        for(std::size_t seq=0;seq<ack_ns.size();++seq)
        {
            const auto stamp=origin+std::chrono::nanoseconds(ack_ns[seq]);
            check(restored.acknowledge(seq,16,stamp) && prior.acknowledge(seq,16,stamp));
            if(seq>=7)
            {
                const auto at=origin+std::chrono::nanoseconds(admission_ns[seq-7]);
                check(restored.admit(at).admitted);
                check(prior.admit(at).admitted==(seq<11));
            }
        }
        const auto last=origin+std::chrono::nanoseconds(admission_ns.back());
        check(std::abs(restored.headroom(last)*1000-71.372786298)<1e-8);
        check(!restored.admit(time(.131)).admitted); // still rejects low reserve
        // Synthetic cabinet starts LATER than the write anchor and consumes
        // at every supported rate. The estimate must never exceed its
        // unplayed ACKed duration; a permitted full work cap + reserve fits.
        for(double cap:{.032,.048,.064,.080})for(double rate:{.999,1.,1.001})for(double delay:{0.,.003,.020})
        {
            Guard simulated(cap);simulated.start(origin);
            for(std::uint32_t seq=0;seq<2000;++seq)
            {
                const double now=.010+seq*.0155;
                check(simulated.acknowledge(seq,16,time(now)));
                const double actual=.016*(seq+1)-rate*std::max(0.,now-delay);
                check(simulated.headroom(time(now))<=actual+1e-12);
                const auto a=simulated.admit(time(now));
                if(a.admitted)check(actual>cap+Guard::kSendAckReserveS);
            }
        }
        std::cout<<"ACK accounting, reserve expiry, invalidation and conservative clock-model admission passed\n";
        return 0;
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
