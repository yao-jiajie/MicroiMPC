#pragma once

#include "acked_queue_guard.h"
#include <microi_mpc/transport/agilebot_client.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <fstream>
#include <filesystem>
#include <stdexcept>
#include <utility>
#include <vector>

namespace c12b_test
{
    using Clock = std::chrono::steady_clock;
    using Json = nlohmann::json;
    struct Stamp
    {
        Clock::time_point steady = Clock::now();
        double unix_s = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        Json json() const
        {
            return {{"steady_ns",std::chrono::duration_cast<std::chrono::nanoseconds>(steady.time_since_epoch()).count()},
                    {"unix_s",unix_s}};
        }
    };
    // A host-time estimate, not playback telemetry. Even if the entire stream
    // remained queued at the final write, allow its whole duration plus margin.
    inline double playoutWaitSeconds(std::size_t samples)
    {
        if(samples==0 || samples>65536)throw std::runtime_error("invalid bounded stream length for play-out");
        return .001*static_cast<double>(samples)+.250;
    }
    struct Packet
    {
        std::uint32_t seq=0;
        std::size_t samples=0;
        bool final=false, sent=false, ack_requested=false, acknowledged=false;
        Stamp send_begin, send_end, ack_begin, ack_end;
    };
    class StreamObserver final : public microi_mpc::transport::RealtimeTransport
    {
        using Result = microi_mpc::Result<void>;
        microi_mpc::transport::RealtimeTransport& delegate_;
        std::vector<Packet> packets_;
        Json events_=Json::array();
        std::size_t sent_samples_=0;
        std::optional<AckedQueueGuard> queue_guard_;
        std::size_t startup_segments_=2;
        bool opportunistic_=false;
        std::optional<Clock::time_point> admitted_deadline_;
        std::optional<std::uint32_t> admitted_seq_;
        struct BudgetTrace { std::uint32_t seq; Stamp time; AckedQueueGuard::Admission admission; double work_s=0; };
        std::vector<BudgetTrace> admissions_;
        struct SendTrace { std::uint32_t seq; Stamp time; double headroom_s; bool admitted; };
        std::vector<SendTrace> send_checks_;
    public:
        explicit StreamObserver(microi_mpc::transport::RealtimeTransport& delegate,
                                double queued_work_cap_s=0, std::size_t startup_segments=2, bool opportunistic=false):
            delegate_(delegate),startup_segments_(startup_segments),opportunistic_(opportunistic)
        {
            packets_.reserve(4096);
            if(opportunistic_)
            {
                if(startup_segments_!=2 || queued_work_cap_s!=0)throw std::runtime_error("opportunistic work requires original two-packet startup");
                queue_guard_.emplace(.032);admissions_.reserve(4096);send_checks_.reserve(4096);
            }
            if(queued_work_cap_s>0)
            {
                if(startup_segments_!=8)throw std::runtime_error("queued experiment requires eight startup holds");
                queue_guard_.emplace(queued_work_cap_s);admissions_.reserve(4096);send_checks_.reserve(4096);
            }
        }
        void event(const char* name, Json details=Json::object())
        { details["event"]=name;details["time"]=Stamp{}.json();events_.push_back(std::move(details)); }
        Result sendCommand(const microi_mpc::transport::RealtimeCommand&) override
        { return Result::failure(microi_mpc::ErrorCode::kInvalidArgument,"first-goal test requires complete packets"); }
        Result sendSegment(const std::vector<microi_mpc::transport::RealtimeCommand>& points) override
        {
            if(points.empty() || packets_.size()==4096 || points.front().seq!=packets_.size())
                return Result::failure(microi_mpc::ErrorCode::kInvalidArgument,"invalid observed packet sequence/capacity");
            if(queue_guard_ && points.front().seq>=startup_segments_)
            {
                const Stamp at;
                const double h=queue_guard_->headroom(at.steady);
                const bool admitted=admitted_seq_==points.front().seq &&
                    (opportunistic_ ? h>.003 && admitted_deadline_ && at.steady<=*admitted_deadline_
                                    : queue_guard_->canSend(at.steady));
                send_checks_.push_back({points.front().seq,at,h,admitted});admitted_seq_.reset();
                if(!admitted)return Result::failure(microi_mpc::ErrorCode::kTimeout,
                    "open-loop queue reserve exhausted before send");
            }
            packets_.emplace_back();auto& packet=packets_.back();
            packet.seq=points.front().seq;packet.samples=points.size();packet.final=points.front().last_fragment;
            packet.send_begin=Stamp{};
            if(queue_guard_ && packet.seq==0)queue_guard_->start(packet.send_begin.steady);
            auto result=delegate_.sendSegment(points);
            packet.send_end=Stamp{};packet.sent=bool(result);
            if(result)sent_samples_+=points.size();
            else if(queue_guard_)queue_guard_->invalidate();
            return result;
        }
        Result waitAck(std::uint32_t seq) override
        {
            if(seq>=packets_.size())return Result::failure(microi_mpc::ErrorCode::kInvalidArgument,"unknown ACK sequence");
            auto& packet=packets_[seq];packet.ack_requested=true;packet.ack_begin=Stamp{};
            auto result=delegate_.waitAck(seq);packet.ack_end=Stamp{};packet.acknowledged=bool(result);
            if(queue_guard_)
            {
                if(!result){queue_guard_->invalidate();return result;}
                if(!queue_guard_->acknowledge(seq,packet.samples,packet.ack_end.steady))
                    return Result::failure(microi_mpc::ErrorCode::kProtocolError,"invalid ACK queue accounting");
                if(!opportunistic_ && seq+1==startup_segments_)return admitNextCycle(seq+1);
            }
            return result;
        }
        Result admitNextCycle(std::uint32_t seq)
        {
            if(!queue_guard_ || opportunistic_)return Result::success();
            if(admissions_.size()==4096 || admitted_seq_)
                return Result::failure(microi_mpc::ErrorCode::kInvalidArgument,"invalid queue budget admission sequence");
            const Stamp at;const auto admission=queue_guard_->admit(at.steady);
            admissions_.push_back({seq,at,admission});
            if(!admission.admitted)return Result::failure(microi_mpc::ErrorCode::kTimeout,
                "insufficient ACKed queue reserve for extended computation: headroom_ms="+
                std::to_string(1000*admission.headroom_s)+" required_ms="+std::to_string(1000*admission.required_s));
            admitted_seq_=seq;return Result::success();
        }
        microi_mpc::Result<double> admitWorkBudget()
        {
            using Out=microi_mpc::Result<double>;
            if(!opportunistic_ || !queue_guard_ || admitted_seq_ || admissions_.size()==4096)
                return Out::failure(microi_mpc::ErrorCode::kInvalidArgument,"invalid per-cycle queue admission");
            const Stamp at;const double h=queue_guard_->headroom(at.steady);
            // Engineering send allowance, plus admission/encoding overhead.
            const double work=AckedQueueGuard::availableWorkSeconds(h);
            const bool ok=work>0;
            const std::uint32_t seq=packets_.size();
            admissions_.push_back({seq,at,{h,ok?work+.003:.0045,ok},ok?work:0});
            if(!ok)return Out::failure(microi_mpc::ErrorCode::kTimeout,"insufficient ACKed queue headroom for work");
            admitted_seq_=seq;
            admitted_deadline_=at.steady+std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(work));
            return Out::success(work);
        }
        Result sendStop() override
        {
            if(queue_guard_)queue_guard_->invalidate();
            event("stop_begin");auto result=delegate_.sendStop();
            event("stop_end",{{"succeeded",bool(result)},{"error",result.message}});return result;
        }
        microi_mpc::Result<bool> pollFeedback(microi_mpc::transport::JointFeedback& out) override
        { return delegate_.pollFeedback(out); }
        std::size_t sentSamples() const { return sent_samples_; }
        Json queueBudgetReport() const
        {
            Json out{{"enabled",bool(queue_guard_)}};
            if(!queue_guard_)return out;
            out.update({{"scope","host lower estimate; no cabinet playback telemetry or clock-rate validation"},
                {"consumption_rate_upper_assumption",AckedQueueGuard::kConsumptionRate},
                {"clock_allowance_ms",1000*AckedQueueGuard::kClockAllowanceS},
                {"send_ack_reserve_ms",opportunistic_?Json(nullptr):Json(1000*AckedQueueGuard::kSendAckReserveS)},
                {"work_cap_ms",1000*queue_guard_->workCap()},{"nominal_work_budget_ms",16},
                {"acknowledged_samples",queue_guard_->acknowledgedSamples()},
                {"anchor","before first socket write"},{"startup_hold_segments",startup_segments_},
                {"policy",opportunistic_?"per_cycle_headroom":"fixed_cap_admission"},
                {"send_allowance_ms",opportunistic_?3.:25.},
                {"admission_overhead_ms",opportunistic_?.5:0.},
                {"ack_wait_reserved",!opportunistic_},
                {"admissions",Json::array()},{"send_checks",Json::array()}});
            for(const auto& e:admissions_)out["admissions"].push_back({{"seq",e.seq},{"time",e.time.json()},
                {"headroom_ms",1000*e.admission.headroom_s},{"required_ms",1000*e.admission.required_s},
                {"admitted",e.admission.admitted},{"admitted_work_ms",1000*e.work_s}});
            for(const auto& e:send_checks_)out["send_checks"].push_back({{"seq",e.seq},{"time",e.time.json()},
                {"headroom_ms",1000*e.headroom_s},{"admitted",e.admitted}});
            return out;
        }
        const Packet& finalPacket() const
        {
            if(packets_.empty() || !packets_.back().final || !packets_.back().sent)
                throw std::runtime_error("successful final packet missing before play-out");
            return packets_.back();
        }
        void write(const std::filesystem::path& directory) const
        {
            Json packets=Json::array();
            for(const auto& p:packets_)
            {
                Json value{{"seq",p.seq},{"samples",p.samples},{"last_fragment",p.final},{"sent",p.sent},
                    {"send_begin",p.send_begin.json()},{"send_end",p.send_end.json()},
                    {"ack_requested",p.ack_requested},{"acknowledged",p.acknowledged}};
                if(p.ack_requested){value["ack_begin"]=p.ack_begin.json();value["ack_end"]=p.ack_end.json();}
                packets.push_back(std::move(value));
            }
            for(const auto& file:{std::make_pair("lifecycle.json",events_),std::make_pair("packet_timing.json",packets)})
            {
                std::ofstream out(directory/file.first);out<<file.second.dump(2)<<'\n';out.flush();
                if(!out)throw std::runtime_error("cannot write stream timing evidence");
            }
        }
    };
}
