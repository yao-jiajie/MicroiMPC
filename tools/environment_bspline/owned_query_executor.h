#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace microi_mpc::experiment
{
    // Static read-only query experiment. Batches own all input/output storage;
    // callbacks never retain pointers into run()'s caller. A delayed original
    // may finish after its duplicate, but can publish only into its old batch.
    template<class Input, class Output> class OwnedQueryExecutor
    {
        using Clock = std::chrono::steady_clock;
        struct Slot
        {
            Input input;
            Output output;
            std::atomic<bool> started{false}, hedged{false}, done{false};
            Clock::time_point began;
            std::exception_ptr error;
        };
        struct Batch
        {
            explicit Batch(std::size_t capacity) : slots(new Slot[capacity]) {}
            std::unique_ptr<Slot[]> slots;
            std::size_t size = 0;
            std::atomic<std::size_t> next{0}, completed{0}, hedges{0};
            std::atomic<bool> closed{false};
            std::uint64_t epoch = 0;
            Clock::time_point published;
        };
       public:
        struct Callbacks
        {
            std::function<void(int,const Input&,Output&)> task;
            std::function<void(Input&,Output&)> prepare;
            std::function<void(int,std::thread::native_handle_type)> configure;
            std::function<void(int)> start;
        };
        struct Report { std::size_t hedges = 0, still_active = 0; };
        OwnedQueryExecutor(int workers, std::size_t capacity, int hedge_us, Callbacks callbacks)
            : workers_(workers), capacity_(capacity), hedge_(hedge_us), callbacks_(std::move(callbacks))
        {
            if (workers < 2 || workers > 8 || !capacity || capacity > 4096 || hedge_us < 50 || hedge_us > 5000 || !callbacks_.task)
                throw std::invalid_argument("invalid owned query executor configuration");
            for (int b = 0; b <= workers; ++b)
            {
                auto batch = std::make_shared<Batch>(capacity);
                if (callbacks_.prepare) for (std::size_t i = 0; i < capacity; ++i)
                    callbacks_.prepare(batch->slots[i].input,batch->slots[i].output);
                batches_.push_back(std::move(batch));
            }
            scratch_.resize(workers);
            if (callbacks_.prepare) for (auto& scratch : scratch_)
            { Input unused; callbacks_.prepare(unused,scratch); }
            try
            {
                for (int lane = 0; lane < workers - 1; ++lane)
                {
                    threads_.emplace_back([this,lane] { worker(lane); });
                    if (callbacks_.configure) callbacks_.configure(lane,threads_.back().native_handle());
                }
            }
            catch (...) { stop(); throw; }
        }
        ~OwnedQueryExecutor() { stop(); }
        void stop()
        {
            { std::lock_guard<std::mutex> lock(mutex_); stopping_ = true; }
            wake_.notify_all();
            for (auto& thread : threads_) if (thread.joinable()) thread.join();
        }
        void drain()
        {
            std::unique_lock<std::mutex> lock(mutex_);
            done_.wait(lock,[&] {return active_ == 0;});
        }
        template<class Fill,class Publish> Report run(std::size_t size, Fill&& fill, Publish&& publish)
        {
            std::shared_ptr<Batch> batch;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (stopping_ || current_ || size > capacity_) throw std::logic_error("owned query executor unavailable");
                // At most workers-1 older batches can be held by delayed
                // lanes, so workers+1 arenas leave a free one without waiting.
                for (auto& candidate : batches_) if (candidate.use_count() == 1) {batch = candidate;break;}
            }
            if (!batch) throw std::logic_error("owned query arena capacity exhausted");
            batch->size = size; batch->next = batch->completed = batch->hedges = 0; batch->closed = false;
            for (std::size_t i = 0; i < size; ++i)
            {
                auto& slot = batch->slots[i]; slot.started = slot.hedged = slot.done = false; slot.error = nullptr;
                fill(i,slot.input);
            }
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (size) batch->next = 1; // reserve the caller's first query
                batch->published = Clock::now();
                batch->epoch = ++epoch_; current_ = batch;
            }
            wake_.notify_all();
            if (size)
            {
                batch->slots[0].began = Clock::now();
                batch->slots[0].started.store(true,std::memory_order_release);
                execute(workers_-1,*batch,0);
            }
            consume(workers_-1,*batch);
            while (batch->completed.load(std::memory_order_acquire) < size)
            {
                bool executed = false;
                for (std::size_t i = 0; i < size; ++i)
                {
                    auto& slot = batch->slots[i];
                    if (slot.done.load(std::memory_order_acquire)) continue;
                    // consume() has exhausted the shared queue, so every
                    // unfinished index has been claimed. Also cover a lane
                    // preempted between claim and publishing its start time.
                    const auto began = slot.started.load(std::memory_order_acquire) ? slot.began : batch->published;
                    if (Clock::now() - began < hedge_ || slot.hedged.exchange(true)) continue;
                    ++batch->hedges;
                    execute(workers_-1,*batch,i); executed = true;
                }
                if (!executed)
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    done_.wait_for(lock,std::chrono::microseconds(25),[&] {return batch->completed.load() == size;});
                }
            }
            Report report;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                batch->closed = true; current_.reset();
                report = {batch->hedges.load(),active_};
            }
            // Every slot's first complete result covers the entire original
            // query. Its late duplicate cannot modify this published result.
            for (std::size_t i = 0; i < size; ++i)
            {
                if (batch->slots[i].error) std::rethrow_exception(batch->slots[i].error);
                publish(i,batch->slots[i].output);
            }
            return report;
        }
       private:
        int workers_;
        std::size_t capacity_;
        std::chrono::microseconds hedge_;
        Callbacks callbacks_;
        std::vector<std::shared_ptr<Batch>> batches_;
        std::vector<Output> scratch_;
        std::vector<std::thread> threads_;
        std::shared_ptr<Batch> current_;
        std::mutex mutex_;
        std::condition_variable wake_,done_;
        std::size_t active_ = 0;
        std::uint64_t epoch_ = 0;
        bool stopping_ = false;
        void execute(int lane, Batch& batch, std::size_t i)
        {
            auto& slot = batch.slots[i];
            std::exception_ptr error;
            try { callbacks_.task(lane,slot.input,scratch_[lane]); }
            catch (...) {error = std::current_exception();}
            std::lock_guard<std::mutex> lock(mutex_);
            if (!slot.done.load(std::memory_order_relaxed))
            {
                try {using std::swap;swap(slot.output,scratch_[lane]);}
                catch (...) {error = std::current_exception();}
                slot.error = error;
                slot.done.store(true,std::memory_order_release);
                batch.completed.fetch_add(1,std::memory_order_release);
                done_.notify_one();
            }
        }
        void consume(int lane, Batch& batch)
        {
            while (!batch.closed.load(std::memory_order_acquire))
            {
                const auto i = batch.next.fetch_add(1,std::memory_order_relaxed);
                if (i >= batch.size) return;
                auto& slot = batch.slots[i];
                slot.began = Clock::now(); slot.started.store(true,std::memory_order_release);
                execute(lane,batch,i);
            }
        }
        void worker(int lane)
        {
            if (callbacks_.start) callbacks_.start(lane);
            std::uint64_t observed = 0;
            for (;;)
            {
                std::shared_ptr<Batch> batch;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    wake_.wait(lock,[&] {return stopping_ || (current_ && current_->epoch != observed);});
                    if (stopping_) return;
                    batch = current_; observed = batch->epoch; ++active_;
                }
                consume(lane,*batch);
                batch.reset();
                { std::lock_guard<std::mutex> lock(mutex_); --active_; done_.notify_one(); }
            }
        }
    };
}
