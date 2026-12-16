#ifndef ED_PROPERTY_INFO_HPP_
#define ED_PROPERTY_INFO_HPP_

#include "ed/io/reader.hpp"
#include "ed/io/writer.hpp"
#include "ed/types.hpp"
#include "ed/variant.hpp"

namespace ed
{

class PropertyInfo
{

public:
    PropertyInfo() = default;

    virtual ~PropertyInfo() = default;

    virtual void serialize(const Variant& /*v*/, io::Writer& /*out*/) const {}

    virtual bool deserialize(io::Reader& /*in*/, Variant& /*v*/) const { return false; }

    [[nodiscard]]
    virtual bool serializable() const
    {
        return false;
    }

private:
};

} // namespace ed

#endif
