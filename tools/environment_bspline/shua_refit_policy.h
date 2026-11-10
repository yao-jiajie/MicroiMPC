#pragma once
namespace shua::detail
{
    // Private experiment switch. Each independent provider worker owns its
    // context; the scope is restored before returning to another query.
    inline thread_local bool scalar_refit_gather = false;
    struct ScalarRefitScope
    {
        bool previous;
        explicit ScalarRefitScope(bool enabled):previous(scalar_refit_gather){scalar_refit_gather=enabled;}
        ~ScalarRefitScope(){scalar_refit_gather=previous;}
    };
}
