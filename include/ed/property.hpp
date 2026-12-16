#ifndef ED_PROPERTY_HPP_
#define ED_PROPERTY_HPP_

#include "ed/types.hpp"
#include "ed/variant.hpp"
#include <cstdint>

namespace ed
{

struct PropertyKeyDBEntry;

struct Property
{
    Property() = default;

    Variant value;
    const PropertyKeyDBEntry* entry = nullptr;
    std::uint64_t revision = -1;
};

} // namespace ed

#endif
