#ifndef ED_INIT_DATA_HPP_
#define ED_INIT_DATA_HPP_

#include "ed/types.hpp"

#include "ed/property_key_db.hpp"
#include <tue/config/configuration.hpp>

namespace ed
{

struct InitData
{
    InitData(ed::PropertyKeyDB& properties_, tue::Configuration& config_) : properties(properties_), config(config_) {}

    // Short-lived aggregate handed to Plugin::initialize; it never outlives the call.
    // NOLINTBEGIN(cppcoreguidelines-avoid-const-or-ref-data-members)
    ed::PropertyKeyDB& properties;
    tue::Configuration& config;
    // NOLINTEND(cppcoreguidelines-avoid-const-or-ref-data-members)
};

} // namespace ed

#endif
