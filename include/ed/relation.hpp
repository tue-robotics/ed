#ifndef ED_RELATION_HPP_
#define ED_RELATION_HPP_

#include "ed/time.hpp"
#include "ed/types.hpp"

#include <geolib/datatypes.hpp>

namespace ed
{

class Relation
{

public:
    virtual ~Relation() = default;

    virtual bool calculateTransform(const Time& /*t*/, geo::Pose3D& /*tf*/) const { return false; }

private:
    //    Idx parent_idx_;
    //    Idx child_idx_;
};

} // end namespace ed

#endif
