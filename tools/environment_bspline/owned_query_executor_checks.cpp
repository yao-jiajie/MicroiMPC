#include "owned_query_executor.h"
#include <future>
#include <iostream>
#include <array>
using namespace microi_mpc::experiment;
using namespace std::chrono_literals;
namespace
{
    void require(bool value, const char* message) {if (!value) throw std::runtime_error(message);}
    struct Input {int value = 0; std::vector<int> payload;};
    struct Output {int value = 0; std::vector<int> payload;};
    using Executor = OwnedQueryExecutor<Input,Output>;
    void delayed()
    {
        std::mutex mutex;std::condition_variable changed;
        bool entered = false, release = false;
        Executor::Callbacks c;
        c.task = [&](int lane,const Input& in,Output& out)
        {
            if (in.value == 0)
            {
                std::unique_lock<std::mutex> lock(mutex);
                changed.wait(lock,[&] {return entered;});
            }
            if (in.value == 1 && lane == 0)
            {
                std::unique_lock<std::mutex> lock(mutex);entered = true;changed.notify_all();
                changed.wait(lock,[&] {return release;});
            }
            out.value = in.value + 7;out.payload = in.payload;
        };
        Executor e(2,64,100,c);
        struct Release {std::mutex& m;std::condition_variable& cv;bool& flag;
            ~Release() {{std::lock_guard<std::mutex> lock(m);flag=true;}cv.notify_all();}} guard{mutex,changed,release};
        auto call = std::async(std::launch::async,[&] {
            std::vector<Output> result(3);
            const auto report = e.run(3,[](auto i,auto& in){in.value=int(i);in.payload={int(i),42};},
                                      [&](auto i,auto& out){result[i].value=out.value;result[i].payload.swap(out.payload);});
            require(report.hedges == 1,"delayed original did not trigger one duplicate");
            for (int i=0;i<3;++i)require(result[i].value==i+7 && result[i].payload==std::vector<int>{i,42},"missing complete output");
            return report;
        });
        if (call.wait_for(2s)!=std::future_status::ready)
        {
            {std::lock_guard<std::mutex> lock(mutex);release=true;}changed.notify_all();
            call.get();throw std::runtime_error("in-flight straggler still blocks completed queries");
        }
        call.get();
        // Destroy old caller buffers; leave old callback blocked while moving
        // through more epochs than the number of preallocated arenas.
        for (int epoch=1;epoch<=2000;++epoch)
        {
            const auto size=std::size_t(1+epoch%63);std::vector<int> result(size);
            e.run(size,[&](auto i,auto& in){in.value=epoch*100+int(i);in.payload={epoch,int(i)};},
                [&](auto i,const auto& out){result[i]=out.value;require(out.payload==std::vector<int>{epoch,int(i)},"old input lifetime corrupted");});
            for(std::size_t i=0;i<size;++i)require(result[i]==epoch*100+int(i)+7,"late publication crossed epochs");
        }
        {std::lock_guard<std::mutex> lock(mutex);release=true;}changed.notify_all();e.drain();
    }
    void ordinary()
    {
        Executor::Callbacks c;c.task=[](int,const Input& in,Output& out){if(in.value==-1)throw std::runtime_error("expected");out.value=in.value*3;};
        Executor e(4,128,100,c);
        for(int epoch=0;epoch<1000;++epoch)
        {
            std::vector<int> result(1+epoch%127);
            e.run(result.size(),[&](auto i,auto& in){in.value=epoch+int(i);},
                  [&](auto i,const auto& out){result[i]=out.value;});
            for(std::size_t i=0;i<result.size();++i)require(result[i]==3*(epoch+int(i)),"ordinary result changed");
        }
        bool failed=false;
        try {e.run(30,[](auto,auto& in){in.value=-1;},[](auto,const auto&){});}
        catch(const std::runtime_error& error){failed=std::string(error.what())=="expected";}
        require(failed,"task failure hidden by duplicate");e.drain();
        e.run(0,[](auto,auto&){},[](auto,const auto&){});
    }
}
int main()
{
    try {delayed();ordinary();std::cout<<"Owned input/output, in-flight duplication, 3000 epochs, failure and drain passed\n";}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
