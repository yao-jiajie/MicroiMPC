#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <type_traits>

namespace shua::detail
{
    // Same representable successor as nextafter(x,+inf), without a CRT call
    // on ordinary finite inputs. Signed zero/subnormals retain IEEE behavior.
    template<class T> inline T nextUp(T value)
    {
        static_assert(std::numeric_limits<T>::is_iec559);
        using Bits=std::conditional_t<sizeof(T)==8,std::uint64_t,std::uint32_t>;
        static_assert(sizeof(Bits)==sizeof(T));
        if(!std::isfinite(value))return std::nextafter(value,std::numeric_limits<T>::infinity());
        if(value==0)return std::numeric_limits<T>::denorm_min();
        Bits bits;
        std::memcpy(&bits,&value,sizeof(bits));
        bits+=(bits>>(sizeof(Bits)*8-1)) ? Bits(-1) : Bits(1);
        std::memcpy(&value,&bits,sizeof(bits));
        return value;
    }
}
