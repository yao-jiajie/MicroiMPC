#include "stream_observer.h"
#include <microi_mpc/transport/recording_transport.h>
#include <iostream>
#include <thread>

int main(int argc,char** argv)
{
    try
    {
        using namespace microi_mpc;
        auto check=[](bool value){if(!value)throw std::runtime_error("play-out/timing regression");};
        // Reproduce the end-of-stream hazard: 16 queued packets need 256 ms.
        // A 60 ms final wait can close while these packets are still playing.
        check(.060 < 16*.016);
        check(c12b_test::playoutWaitSeconds(11104)>16*.016);
        check(c12b_test::playoutWaitSeconds(65536)>65.536);
        for(auto count:{std::size_t(0),std::size_t(65537)})
        {
            bool rejected=false;try{c12b_test::playoutWaitSeconds(count);}catch(...){rejected=true;}
            check(rejected);
        }
        transport::RecordingTransport sink;
        c12b_test::StreamObserver observer(sink);
        std::vector<transport::RealtimeCommand> points(16);
        check(bool(observer.sendSegment(points)));
        check(bool(observer.waitAck(0)));
        for(auto& p:points){p.seq=1;p.last_fragment=true;}
        check(bool(observer.sendSegment(points)));
        check(observer.sentSamples()==32 && observer.finalPacket().seq==1);
        check(observer.finalPacket().send_end.steady>=observer.finalPacket().send_begin.steady);
        check(!observer.sendSegment(points)); // no retry or duplicate send
        check(sink.segment_sizes==std::vector<int>({16,16}));
        const std::filesystem::path output=argc>1?argv[1]:"playout_check";
        std::filesystem::create_directories(output);observer.event("checked");observer.write(output);
        std::ifstream f(output/"packet_timing.json");const auto json=c12b_test::Json::parse(f);
        check(json.size()==2 && json[0]["acknowledged"]==true && json[1]["ack_requested"]==false);
        check(json[0]["send_end"]["steady_ns"]<=json[0]["ack_end"]["steady_ns"]);
        transport::RecordingTransport failed;failed.fail_ack_at=0;
        c12b_test::StreamObserver failure(failed);
        for(auto& p:points){p.seq=0;p.last_fragment=false;}
        check(bool(failure.sendSegment(points)) && !failure.waitAck(0));
        check(bool(failure.sendStop()) && failed.stops==1);
        // No long work may start until all startup ACKs have bought enough
        // reserve. Test a deliberately slow last ACK with a synthetic sink.
        struct SlowLastAck final:transport::RecordingTransport
        {
            microi_mpc::Result<void> waitAck(std::uint32_t seq) override
            {
                if(seq==7)std::this_thread::sleep_for(std::chrono::milliseconds(40));
                return RecordingTransport::waitAck(seq);
            }
        } slow;
        c12b_test::StreamObserver low(slow,.080,8);
        for(std::uint32_t seq=0;seq<8;++seq)
        {
            for(auto& p:points){p.seq=seq;p.last_fragment=false;}
            check(bool(low.sendSegment(points)));
        }
        for(std::uint32_t seq=0;seq<7;++seq)check(bool(low.waitAck(seq)));
        check(!low.waitAck(7));
        const auto rejected=low.queueBudgetReport();
        check(rejected["acknowledged_samples"]==128 && rejected["admissions"].size()==1 &&
              rejected["admissions"][0]["admitted"]==false && slow.sent.size()==128);
        check(bool(low.sendStop()) && slow.stops==1);
        transport::RecordingTransport fast;
        c12b_test::StreamObserver enough(fast,.032,8);
        for(std::uint32_t seq=0;seq<8;++seq)
        {
            for(auto& p:points)p.seq=seq;
            check(bool(enough.sendSegment(points)));
        }
        for(std::uint32_t seq=0;seq<8;++seq)check(bool(enough.waitAck(seq)));
        for(auto& p:points)p.seq=8;
        check(bool(enough.sendSegment(points)) && bool(enough.waitAck(8)));
        check(bool(enough.admitNextCycle(9)));
        // A pending admission expires before send if the host is delayed.
        std::this_thread::sleep_for(std::chrono::milliseconds(135));
        for(auto& p:points)p.seq=9;
        check(!enough.sendSegment(points) && fast.sent.size()==144);
        check(enough.queueBudgetReport()["send_checks"].back()["admitted"]==false);
        std::cout<<"play-out bounds, packet/ACK chronology and failure capture passed\n";
        return 0;
    }
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
