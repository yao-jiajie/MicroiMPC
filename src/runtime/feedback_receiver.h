#pragma once
#include "microi_mpc/runtime/microi_mpc_runtime.h"
#include "microi_mpc/transport/agilebot_client.h"
#include "queued_work_budget.h"
#include <atomic>
#include <cerrno>
#include <condition_variable>
#include <mutex>
#include <sstream>
#include <thread>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

namespace microi_mpc::detail
{
    /// One UDP owner, independent of blocking TCP ACKs. Destruction joins it.
    class FeedbackSession
    {
        using Clock = std::chrono::steady_clock;
        struct Received
        {
            transport::JointFeedback sample;
            Clock::time_point received;
        };
        MicroiMPC& stream_;
        transport::RealtimeTransport& transport_;
        estimation::AnalyticCommandHistory history_;
        estimation::ServoFeedbackObserver observer_;
        std::mutex mutex_;
        std::condition_variable cv_;
        std::deque<Received> pending_;
        std::string failure_;
        std::atomic<bool> stop_{false};
        Clock::time_point origin_ = Clock::now();
        std::optional<Received> latest_;
        double last_received_time_ = -1;
        std::uint64_t received_ = 0, discarded_ = 0;
        int receiver_cpu_ = -1;
        int receiver_priority_ = 0;
        std::function<Result<void>()> receiver_setup_;
        bool startup_complete_ = false;
        std::atomic<std::int64_t> last_poll_ns_{0}, maximum_poll_gap_ns_{0};
        std::thread receiver_;
        std::string failureContext(const std::string& message)
        {
            const auto now = Clock::now();
            const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
            const auto poll_ns = last_poll_ns_.load(std::memory_order_relaxed);
            std::lock_guard<std::mutex> lock(mutex_);
            std::ostringstream out;
            out << message << " (feedback receiver: received=" << received_ << ", discarded=" << discarded_
                << ", pending=" << pending_.size() << ", last_received_time_s=" << last_received_time_
                << ", history_tail_s=" << history_.tailTime()
                << ", last_poll_age_ms=" << (poll_ns ? (now_ns - poll_ns) * 1e-6 : -1)
                << ", maximum_poll_gap_ms=" << maximum_poll_gap_ns_.load(std::memory_order_relaxed) * 1e-6
                << ')';
            return out.str();
        }
        void receive()
        {
#ifdef __linux__
            static_cast<void>(pthread_setname_np(pthread_self(), "mmpc_feedback"));
            sched_param requested{}; requested.sched_priority=receiver_priority_;
            const int requested_policy=receiver_priority_ ? SCHED_RR : SCHED_OTHER;
            sched_param ordinary{};
            int error = pthread_setschedparam(pthread_self(), SCHED_OTHER, &ordinary);
            if (!error && receiver_cpu_ >= 0)
            {
                cpu_set_t mask;
                CPU_ZERO(&mask);
                CPU_SET(receiver_cpu_, &mask);
                error = pthread_setaffinity_np(pthread_self(), sizeof(mask), &mask);
            }
            std::string setup_failure;
            if(!error && receiver_priority_)
            {
                if(receiver_setup_)
                {
                    try
                    {
                        auto result=receiver_setup_();
                        if(!result) { error=EPERM; setup_failure=result.message; }
                    }
                    catch(const std::exception& e) { error=EPERM; setup_failure=e.what(); }
                    catch(...) { error=EPERM; setup_failure="receiver setup exception"; }
                }
                else error=pthread_setschedparam(pthread_self(),requested_policy,&requested);
            }
            int effective_policy=0; sched_param effective{};
            // RealtimeKit changes kernel policy from another process; use
            // kernel queries rather than libpthread's cached policy fields.
            if(!error)
            {
                effective_policy=sched_getscheduler(0);
                if(effective_policy<0 || sched_getparam(0,&effective)) error=errno;
            }
            if(!error && ((effective_policy&~SCHED_RESET_ON_FORK)!=requested_policy ||
                         effective.sched_priority!=receiver_priority_)) error=EINVAL;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                startup_complete_=true;
                if(error) failure_="feedback receiver scheduling/affinity failed errno="+std::to_string(error)+
                    " effective_policy="+std::to_string(effective_policy)+
                    " effective_priority="+std::to_string(effective.sched_priority)+
                    (setup_failure.empty() ? std::string() : ": "+setup_failure);
                cv_.notify_all();
            }
            if(error) return;
#else
            {
                std::lock_guard<std::mutex> lock(mutex_);
                startup_complete_=true;
                if(receiver_priority_) failure_="feedback receiver realtime scheduling requires Linux";
                cv_.notify_all();
                if(!failure_.empty()) return;
            }
#endif
            while (!stop_.load())
            {
                const auto poll_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                         Clock::now().time_since_epoch()).count();
                const auto previous = last_poll_ns_.exchange(poll_ns, std::memory_order_relaxed);
                if (previous && poll_ns - previous > maximum_poll_gap_ns_.load(std::memory_order_relaxed))
                    maximum_poll_gap_ns_.store(poll_ns - previous, std::memory_order_relaxed);
                transport::JointFeedback sample;
                auto result = transport_.pollFeedback(sample);
                if (!result)
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    failure_ = result.message;
                    cv_.notify_all();
                    return;
                }
                if (!result.value)
                {
                    std::this_thread::sleep_for(std::chrono::microseconds(250));
                    continue;
                }
                auto now = Clock::now();
                double t = transport::trajTimeToSeconds(sample.time_stamp);
                std::lock_guard<std::mutex> lock(mutex_);
                ++received_;
                if (t <= last_received_time_)
                {
                    ++discarded_;
                    continue;
                }
                if (pending_.size() >= 1024)
                {
                    failure_ = "feedback receiver overflow";
                    cv_.notify_all();
                    return;
                }
                last_received_time_ = t;
                pending_.push_back({sample, now});
                cv_.notify_all();
            }
        }

       public:
        FeedbackSession(MicroiMPC& stream, transport::RealtimeTransport& bus, int receiver_cpu = -1,
                        int receiver_priority = 0, std::function<Result<void>()> setup = {})
            : stream_(stream),
              transport_(bus),
              history_(stream.model().jointLimit().dof),
              observer_(stream.config().feedback, stream.model().jointLimit().dof,
                        stream.estimator().commandPosition()),
              receiver_cpu_(receiver_cpu),
              receiver_priority_(receiver_priority),
              receiver_setup_(std::move(setup)),
              receiver_([this] { receive(); })
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock,[&] {return startup_complete_;});
        }
        ~FeedbackSession()
        {
            stop_.store(true);
            if (receiver_.joinable()) receiver_.join();
        }
        void markOrigin() { origin_ = Clock::now(); }
        Result<void> startupResult()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return failure_.empty() ? Result<void>::success() :
                Result<void>::failure(ErrorCode::kSessionNotReady,failure_);
        }
        Result<void> append(const estimation::AnalyticCommandSegment& s) { return history_.append(s); }
        Result<void> prepare(bool first)
        {
            std::deque<Received> ready;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                if (first && pending_.empty() && failure_.empty())
                    cv_.wait_for(lock, std::chrono::milliseconds(10),
                                 [&] { return !pending_.empty() || !failure_.empty(); });
                if (!failure_.empty()) return Result<void>::failure(ErrorCode::kCommunicationError, failure_);
                while (!pending_.empty() &&
                       transport::trajTimeToSeconds(pending_.front().sample.time_stamp) <= history_.tailTime() + 1e-9)
                {
                    ready.push_back(pending_.front());
                    pending_.pop_front();
                }
            }
            for (const auto& r : ready)
            {
                auto updated = observer_.update(r.sample, history_);
                if (!updated) return Result<void>::failure(updated.code, failureContext(updated.message));
                latest_ = r;
                stream_.pushServoObservation(
                    r.sample.position,
                    static_cast<std::uint32_t>(1000 * transport::trajTimeToSeconds(r.sample.time_stamp)));
            }
            if (!latest_) return Result<void>::failure(ErrorCode::kSessionNotReady, "no timestamped servo feedback");
            auto now = Clock::now();
            double tf = transport::trajTimeToSeconds(latest_->sample.time_stamp);
            double progress_age = std::chrono::duration<double>(now - origin_).count() - tf;
            if (progress_age < -kFeedbackClockGuardSeconds)
                return Result<void>::failure(ErrorCode::kProtocolError, "servo clock ahead of trajectory origin");
            double age = std::max({0.0, progress_age, std::chrono::duration<double>(now - latest_->received).count()});
            auto state = observer_.atTail(history_, age);
            if (!state) return Result<void>::failure(state.code, failureContext(state.message));
            return stream_.setServoPrediction(state.value);
        }
        bool actualAtGoal(const JointPosition& goal, double qtol, double vtol) const
        {
            if (!latest_ || jointMaxAbsDiff(latest_->sample.position, goal) > qtol) return false;
            if (latest_->sample.has_velocity) return jointMaxAbsValue(latest_->sample.velocity) <= vtol;
            return jointMaxAbsValue(stream_.servoPrediction().velocity) <= vtol;
        }
        double latestTime() const { return latest_ ? transport::trajTimeToSeconds(latest_->sample.time_stamp) : -1; }
        // Caller-thread history contains ACKed segments only during live
        // admission. Host origin precedes the first send; the admitted clock
        // skew is deducted rather than treating delayed UDP as queue credit.
        double confirmedQueueHeadroom(Clock::time_point now = Clock::now()) const
        {
            const double host_time = std::chrono::duration<double>(now - origin_).count();
            return history_.tailTime() - std::max(host_time, latestTime()) - kFeedbackClockGuardSeconds;
        }
        bool fresh() const
        {
            return latest_ && std::chrono::duration<double>(Clock::now() - latest_->received).count() <=
                                  stream_.config().feedback.maximum_age_s;
        }
        Result<void> validatePrepared()
        {
            if (!latest_) return Result<void>::failure(ErrorCode::kSessionNotReady, "feedback unavailable before send");
            const double age = std::chrono::duration<double>(Clock::now() - origin_).count() - latestTime();
            if (!fresh() || age > stream_.config().feedback.maximum_age_s)
                return Result<void>::failure(ErrorCode::kSessionNotReady, "prepared feedback expired before send");
            std::deque<Received> pending;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (!failure_.empty()) return Result<void>::failure(ErrorCode::kCommunicationError, failure_);
                pending = pending_;
            }
            auto updated_observer = observer_;
            for (const auto& item : pending)
            {
                if (transport::trajTimeToSeconds(item.sample.time_stamp) > history_.tailTime() + .001)
                    return Result<void>::failure(ErrorCode::kProtocolError,
                                                 "feedback clock passed the confirmed command tail");
                if (transport::trajTimeToSeconds(item.sample.time_stamp) > history_.tailTime()) break;
                auto checked = updated_observer.update(item.sample, history_);
                if (!checked) return checked;
            }
            auto updated = updated_observer.atTail(history_, 0);
            if (!updated) return Result<void>::failure(updated.code, updated.message);
            if (stream_.config().feedback.mode == estimation::FeedbackControlMode::kClosedLoop)
                for (std::size_t j = 0; j < stream_.model().jointLimit().dof; ++j)
                {
                    const auto& frozen = stream_.servoPrediction();
                    double difference = std::abs(updated.value.internal_position[j] - frozen.internal_position[j]) +
                                        std::abs(updated.value.bias[j] - frozen.bias[j]);
                    if (difference > stream_.config().feedback.position_uncertainty_rad)
                        return Result<void>::failure(ErrorCode::kLimitViolation,
                                                     "new feedback invalidated prepared model-error envelope");
                }
            return Result<void>::success();
        }
    };
}  // namespace microi_mpc::detail
