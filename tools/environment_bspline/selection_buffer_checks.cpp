#include "selection_buffer.h"
#include "repeat_admission.h"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <new>

namespace
{
    thread_local bool count_allocations = false;
    thread_local std::size_t allocations = 0;
    void require(bool value,const char* message) { if (!value) throw std::runtime_error(message); }
}
void* operator new(std::size_t n)
{
    if (count_allocations) ++allocations;
    if (auto* p=std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p,std::size_t) noexcept { std::free(p); }

int main()
{
    using microi_mpc::experiment::SelectionBuffer;
    try
    {
        std::size_t dynamic_allocations = 0;
        for (bool fixed:{false,true})
        {
            unsigned state = 91;
            for (int sample=0;sample<2000;++sample)
            {
                std::vector<SelectionBuffer::Value> all;
                for (int i=0;i<1+sample%91;++i)
                {
                    state = state*1664525U+1013904223U;
                    all.emplace_back(double(state%13),std::size_t(i));
                }
                const auto expected = all;
                auto sorted = expected;
                std::sort(sorted.begin(),sorted.end());
                allocations = 0;
                count_allocations = true;
                SelectionBuffer selected(fixed);
                for (const auto& item:all)
                {
                    selected.push_back(item);
                    std::sort(selected.begin(),selected.end());
                    if (selected.size()>3) selected.pop_back();
                }
                SelectionBuffer retained(fixed);
                retained.swap(selected);
                count_allocations = false;
                if (fixed) require(allocations == 0,"fixed selection allocated");
                else dynamic_allocations += allocations;
                require(selected.empty() && retained.size() == std::min(std::size_t(3),all.size()),"selection swap/size mismatch");
                require(std::equal(retained.begin(),retained.end(),sorted.begin()),"nearest-three order or tie mismatch");
            }
        }
        require(dynamic_allocations > 0,"allocation comparison was not exercised");
        SelectionBuffer full(true);
        for (int i=0;i<4;++i) full.emplace_back(i,i);
        bool overflow = false;
        try { full.emplace_back(5,5); } catch (const std::logic_error&) { overflow = true; }
        require(overflow && full.size() == 4,"fixed overflow silently discarded a selection");
        microi_mpc::experiment::RepeatAdmission admission;
        std::array<double,6> pose{};
        require(!admission.admit(pose) && admission.admit(pose),"repeat admission did not distinguish first use");
        pose[1] = -0.;
        require(admission.admit(pose),"signed zero changed the repetition hint");
        admission.clear();
        require(!admission.admit(pose),"revision reset retained repetition history");
        std::size_t cold = 0;
        for (int i=1;i<=10000;++i)
        {
            pose[0] = i*.0001;
            cold += !admission.admit(pose);
            require(admission.admit(pose),"immediate pose repetition was missed");
        }
        require(cold>9900,"repetition filter admitted the cold stream");
        std::cout << "Fixed nearest-three insertion/swap/ties passed with zero buffer allocations; vector path allocated "
                  << dynamic_allocations << " times\n";
    }
    catch (const std::exception& e) { count_allocations = false; std::cerr << e.what() << '\n'; return 1; }
}
