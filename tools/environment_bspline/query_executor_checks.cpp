#include "query_batch_executor.h"

#include <array>
#include <chrono>
#include <future>
#include <iostream>
#include <stdexcept>

using microi_mpc::experiment::QueryBatchExecutor;
using namespace std::chrono_literals;
namespace
{
    void require(bool ok,const char* message) { if (!ok) throw std::runtime_error(message); }
    struct Latch
    {
        std::mutex mutex;
        std::condition_variable changed;
        bool entered = false,released = false;
        void wait()
        {
            std::unique_lock<std::mutex> lock(mutex);
            entered = true;
            changed.notify_all();
            changed.wait(lock,[&] { return released; });
        }
        void release() { { std::lock_guard<std::mutex> lock(mutex); released = true; } changed.notify_all(); }
        void ready()
        {
            std::unique_lock<std::mutex> lock(mutex);
            if (!changed.wait_for(lock,2s,[&] { return entered; }))
                throw std::runtime_error("worker did not start");
        }
    };
    void delayed(bool completion,int spin=0,int worker_spin=0)
    {
        Latch delayed;
        std::array<std::atomic<int>,64> visits{};
        std::vector<int>* output = nullptr;
        std::atomic<int> callbacks{0};
        QueryBatchExecutor::Callbacks c;
        c.start = [&](int worker) { if (worker == 3) delayed.wait(); };
        c.enter = [&](int,std::uint64_t) { ++callbacks; };
        c.leave = [&](int,std::uint64_t) { --callbacks; };
        c.task = [&](int,std::size_t i)
        {
            require(visits[i].fetch_add(1) == 0,"task executed twice");
            (*output)[i] = int(i)+91;
        };
        QueryBatchExecutor executor(4,2,true,completion,std::move(c),false,spin,worker_spin);
        struct Release { Latch& latch; ~Release() { latch.release(); } } release{delayed};
        delayed.ready();
        std::vector<int> first(2,-1);
        output = &first;
        auto call = std::async(std::launch::async,[&] { return executor.run(first.size()); });
        if (completion)
        {
            if (call.wait_for(2s) != std::future_status::ready)
            {
                delayed.release(); call.get();
                throw std::runtime_error("completion waited for a worker without a task");
            }
        }
        else
        {
            while (visits[1].load() == 0) std::this_thread::yield();
            require(call.wait_for(10ms) == std::future_status::timeout,"barrier failed to wait for all workers");
            delayed.release();
        }
        const auto report = call.get();
        require(report.admitted_workers == (completion ? 1U : 4U),"incorrect worker admission");
        require(callbacks == 0 && first[0] == 91 && first[1] == 92,"premature result publication");
        // Destroy each caller buffer after run returns. One worker may skip
        // hundreds of epochs and then join a new batch with a different shape.
        for (int epoch=0;epoch<1200;++epoch)
        {
            for (auto& visit:visits) visit = 0;
            std::vector<int> values(1+epoch%61,-1);
            output = &values;
            executor.run(values.size());
            require(callbacks == 0,"batch callback outlived caller buffers");
            for (std::size_t i=0;i<values.size();++i)
                require(visits[i] == 1 && values[i] == int(i)+91,"cross-epoch or missing output");
            if (epoch == 500) delayed.release();
        }
    }
    void failures(bool dynamic,bool completion,bool caller = false,int spin=0,int worker_spin=0)
    {
        std::array<std::atomic<int>,73> visits{};
        bool fail = true;
        QueryBatchExecutor::Callbacks c;
        c.task = [&](int,std::size_t i)
        {
            ++visits[i];
            if (fail && i == 17) throw std::runtime_error("injected task error");
        };
        QueryBatchExecutor executor(4,3,dynamic,completion,std::move(c),caller,spin,worker_spin);
        bool rejected = false;
        try { executor.run(visits.size()); } catch (const std::runtime_error&) { rejected = true; }
        require(rejected,"task failure was not propagated");
        for (const auto& visit:visits) require(visit == 1,"failure returned before task coverage completed");
        fail = false;
        executor.run(visits.size());
        for (const auto& visit:visits) require(visit == 2,"executor not reusable after failure");
        require(executor.run(0).admitted_workers == 0,"empty batch invoked callbacks");
    }
    void callerCoverage()
    {
        Latch delayed;
        std::atomic<int> started{0},in_callbacks{0};
        std::array<std::atomic<int>,73> visits{};
        std::vector<int>* output = nullptr;
        const auto owner = std::this_thread::get_id();
        QueryBatchExecutor::Callbacks c;
        c.start = [&](int) { ++started; delayed.wait(); };
        c.enter = [&](int,std::uint64_t) { ++in_callbacks; };
        c.leave = [&](int,std::uint64_t) { --in_callbacks; };
        c.task = [&](int lane,std::size_t i)
        {
            require((lane == 3) == (std::this_thread::get_id() == owner),"caller lane ran on wrong thread");
            require(visits[i].fetch_add(1) == 0,"caller mode duplicated a task");
            (*output)[i] = int(i)*7;
        };
        QueryBatchExecutor executor(4,2,true,true,std::move(c),true);
        struct Release { Latch& latch; ~Release() { latch.release(); } } release{delayed};
        const auto limit = std::chrono::steady_clock::now()+2s;
        while (started != 3 && std::chrono::steady_clock::now()<limit) std::this_thread::yield();
        require(started == 3,"caller mode did not create exactly three background lanes");
        for (int epoch=0;epoch<1200;++epoch)
        {
            for (auto& v:visits) v = 0;
            std::vector<int> values(1+epoch%73,-1);
            output = &values;
            const auto report = executor.run(values.size());
            require(report.admitted_workers >= 1,"caller was not admitted");
            if (epoch < 500) require(report.admitted_workers == 1,"blocked workers entered a caller batch");
            require(in_callbacks == 0,"caller mode returned with live callbacks");
            for (std::size_t i=0;i<values.size();++i)
                require(visits[i] == 1 && values[i] == int(i)*7,"caller mode lost task output");
            if (epoch == 500) delayed.release();
        }
        bool fail = true;
        int visited = 0;
        QueryBatchExecutor::Callbacks single;
        single.task = [&](int lane,std::size_t) { require(lane == 0,"single caller lane mismatch"); ++visited; };
        single.leave = [&](int,std::uint64_t) { if (fail) throw std::runtime_error("injected caller exit failure"); };
        QueryBatchExecutor one(1,2,true,true,std::move(single),true);
        bool caught = false;
        try { one.run(7); } catch (const std::runtime_error&) { caught = true; }
        require(caught && visited == 7,"caller callback failure did not finish task coverage");
        fail = false;
        one.run(3);
        require(visited == 10,"single caller not reusable after callback failure");
    }
}
int main()
{
    try
    {
        delayed(false);
        delayed(true);
        failures(false,false);
        failures(true,false);
        failures(true,true);
        failures(true,true,true);
        callerCoverage();
        delayed(true,100);
        failures(true,true,false,100);
        failures(true,true,true,100);
        delayed(true,100,3000);
        failures(true,true,false,100,3000);
        failures(true,true,true,100,3000);
        bool invalid = false;
        QueryBatchExecutor::Callbacks valid;
        valid.task = [](int,std::size_t) {};
        try { QueryBatchExecutor e(2,1,false,true,valid); } catch (const std::invalid_argument&) { invalid = true; }
        require(invalid,"unsupported completion configuration accepted");
        invalid = false;
        try { QueryBatchExecutor e(2,1,true,false,valid,true); } catch (const std::invalid_argument&) { invalid = true; }
        require(invalid,"caller mode without completion accepted");
        invalid=false;
        try { QueryBatchExecutor e(2,1,true,true,valid,true,2001); } catch(const std::invalid_argument&){invalid=true;}
        require(invalid,"unbounded spin budget accepted");
        invalid=false;
        try { QueryBatchExecutor e(2,1,true,true,valid,true,0,5001); } catch(const std::invalid_argument&){invalid=true;}
        require(invalid,"unbounded worker retention accepted");
        valid.configure = [](int lane,std::thread::native_handle_type)
        { if (lane == 2) throw std::runtime_error("injected thread setup failure"); };
        bool setup_failed = false;
        try { QueryBatchExecutor e(4,1,true,true,valid); } catch (const std::runtime_error&) { setup_failed = true; }
        require(setup_failed,"partial thread setup failure was not propagated");
        std::cout << "Delayed-worker admission, epoch lifetimes, exact task coverage, barrier mode, exceptions and reuse passed\n";
    }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
