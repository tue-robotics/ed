#ifndef ED_WORLD_MODEL_TRANSFORM_CRAWLER_HPP_
#define ED_WORLD_MODEL_TRANSFORM_CRAWLER_HPP_

#include "ed/time.hpp"
#include "ed/types.hpp"
#include <geolib/datatypes.hpp>

#include <queue>
#include <set>

namespace ed::world_model
{

/**
 * @brief The TransformCrawler class
 *
 * Starting with the given entity ID, this class crawls the world model transformation graph in a breadth-first manner.
 * Each node (world model entity) is only visited once. For each visited entity, the transformation from the root entity
 * (i.e., the given entity) is calculated.
 */
class TransformCrawler
{

    struct Node
    {
        Node(Idx entity_idx_, const geo::Pose3D& transform_) : entity_idx(entity_idx_), transform(transform_) {}
        Idx entity_idx;
        geo::Pose3D transform;
    };

public:
    TransformCrawler(const WorldModel& wm, const UUID& root_id, const Time& time);

    bool next();

    [[nodiscard]]
    bool hasNext() const
    {
        return !queue_.empty();
    }

    [[nodiscard]]
    const geo::Pose3D& transform() const
    {
        return queue_.front().transform;
    }

    [[nodiscard]]
    const EntityConstPtr& entity() const;

private:
    // The crawler is a cursor over a world model it does not own.
    // NOLINTNEXTLINE(cppcoreguidelines-avoid-const-or-ref-data-members)
    const WorldModel& wm_;

    Time time_;

    std::set<Idx> visited_;

    std::queue<Node> queue_;

    void pushChildren(const Entity& e, const geo::Pose3D& transform);
};

} // namespace ed::world_model

// end namespace ed

#endif
