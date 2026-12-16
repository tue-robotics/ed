#ifndef ED_PROPERTY_KEY_HPP_
#define ED_PROPERTY_KEY_HPP_

#include "ed/types.hpp"

namespace ed
{

struct PropertyKeyDBEntry;

template <typename T> struct PropertyKey
{
    PropertyKey() = default;
    Idx idx{INVALID_IDX};

    const PropertyKeyDBEntry* entry{nullptr};

    [[nodiscard]]
    bool valid() const
    {
        return idx != INVALID_IDX;
    }
};

} // namespace ed

#endif
