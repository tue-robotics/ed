#ifndef ED_MEASUREMENT_CONVEX_HULL_HPP_
#define ED_MEASUREMENT_CONVEX_HULL_HPP_

#include "ed/convex_hull.hpp"
#include "geolib/datatypes.hpp"

namespace ed
{

struct MeasurementConvexHull
{
    ConvexHull convex_hull;
    geo::Pose3D pose;
    double timestamp{};
};

} // namespace ed

#endif
