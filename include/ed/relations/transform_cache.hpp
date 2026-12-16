#ifndef ED_TRANSFORM_CACHE_HPP_
#define ED_TRANSFORM_CACHE_HPP_

#include "ed/relation.hpp"
#include "ed/time_cache.hpp"

namespace ed
{

class TransformCache : public ed::Relation
{

public:
    TransformCache();

    ~TransformCache() override;

    bool calculateTransform(const Time& t, geo::Pose3D& tf) const override;

    void insert(const Time& t, const geo::Pose3D& tf) { cache_.insert(t, tf); }

private:
    // Transforms, ordered in time
    TimeCache<geo::Pose3D> cache_;
};

} // end namespace ed

#endif
