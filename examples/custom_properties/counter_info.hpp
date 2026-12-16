#ifndef ED_EXAMPLES_CUSTOM_PROPERTIES_PLUGIN_COUNTER_INFO_HPP_
#define ED_EXAMPLES_CUSTOM_PROPERTIES_PLUGIN_COUNTER_INFO_HPP_

#include <ed/property_info.hpp>

class CounterInfo : public ed::PropertyInfo
{

public:
    void serialize(const ed::Variant& v, ed::io::Writer& w) const override
    {
        int const counter = v.getValue<int>();
        w.writeValue("value", counter);
    }

    bool deserialize(ed::io::Reader& r, ed::Variant& v) const override
    {
        int counter = 0;
        r.readValue("value", counter);
        v.setValue<int>(counter);

        return true;
    }

    [[nodiscard]]
    bool serializable() const override
    {
        return true;
    }
};

#endif
