#pragma once
#include <sys/resource.h>
#include <stdexcept>

namespace microi_mpc::experiment
{
    struct QueryThreadStats
    {
        long minor_faults = 0,major_faults = 0,voluntary = 0,involuntary = 0;
        static QueryThreadStats read()
        {
            rusage value{};
            if (getrusage(RUSAGE_THREAD,&value)) throw std::runtime_error("thread usage query failed");
            return {value.ru_minflt,value.ru_majflt,value.ru_nvcsw,value.ru_nivcsw};
        }
        QueryThreadStats operator-(const QueryThreadStats& previous) const
        {
            return {minor_faults-previous.minor_faults,major_faults-previous.major_faults,
                    voluntary-previous.voluntary,involuntary-previous.involuntary};
        }
    };
}
