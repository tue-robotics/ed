#ifndef ED_HELPERS_MSG_CONVERSIONS_HPP_
#define ED_HELPERS_MSG_CONVERSIONS_HPP_

#include "ed/entity.hpp"
#include "ed_interfaces/msg/entity_info.hpp"
#include "ed_interfaces/msg/sub_volume.hpp"
#include "ed_interfaces/msg/volume.hpp"

#include "geolib/Box.hpp"
#include "geolib/CompositeShape.hpp"
#include "geolib/datatypes.hpp"
#include "geolib/ros/msg_conversions.hpp"
#include "geolib/Shape.hpp"

#include "tue/config/yaml_emitter.hpp"

#include <shape_msgs/msg/solid_primitive.hpp>

#include <rclcpp/time.hpp>

namespace ed
{

// ------------------------------ TO ROS ------------------------------

/**
 * @brief converting geo::ShapeConstPtr to ed_interfaces::msg::SubVolume message
 * @param shape geo::ShapeConstPtr as input
 * @param msg filled ed_interfaces::msg::SubVolume message as output
 */
inline void convert(const geo::ShapeConstPtr& shape, ed_interfaces::msg::SubVolume& sub_Volume)
{
    geo::Vector3 const min = shape->getBoundingBox().getMin();
    geo::Vector3 const max = shape->getBoundingBox().getMax();

    geo::Vector3 const pos = (min + max) / 2;
    geo::Vector3 const size = max - min;

    geo::convert(pos, sub_Volume.center_point.point);

    sub_Volume.geometry.type = shape_msgs::msg::SolidPrimitive::BOX;
    sub_Volume.geometry.dimensions.resize(3, 0);
    sub_Volume.geometry.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = size.x;
    sub_Volume.geometry.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = size.y;
    sub_Volume.geometry.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = size.z;
}

/**
 * @brief converting ed::Entity to ed_interfaces::msg::EntityInfo message
 * @param e ed::Entity as input
 * @param msg filled ed_interfaces::msg::EntityInfo message as output
 */
inline void convert(const ed::Entity& e, ed_interfaces::msg::EntityInfo& msg)
{
    msg.id = e.id().str();
    msg.type = e.type();

    msg.types.resize(0);
    for (const auto& it : e.types())
        msg.types.push_back(it);

    msg.existence_probability = static_cast<float>(e.existenceProbability());

    // Convex hull
    const ed::ConvexHull& convex_hull = e.convexHull();
    if (!convex_hull.points.empty())
    {
        msg.z_min = convex_hull.z_min;
        msg.z_max = convex_hull.z_max;

        msg.convex_hull.resize(convex_hull.points.size());
        for (unsigned int i = 0; i < msg.convex_hull.size(); ++i)
        {
            msg.convex_hull[i].x = convex_hull.points[i].x;
            msg.convex_hull[i].y = convex_hull.points[i].y;
            msg.convex_hull[i].z = 0;
        }
    }
    else
    {
        msg.convex_hull.resize(0);
        msg.z_min = 0;
        msg.z_max = 0;
    }

    msg.has_shape = (e.visual() != nullptr);
    msg.has_pose = e.hasPose();
    if (e.hasPose())
    {
        geo::convert(e.pose(), msg.pose);
    }

    msg.last_update_time = rclcpp::Time(static_cast<int64_t>(e.lastUpdateTimestamp() * 1e9));

    if (!e.data().empty())
    {
        std::stringstream ss;
        tue::config::YAMLEmitter::emit(e.data(), ss);

        msg.data = ss.str();
    }
    else
    {
        msg.data = "";
    }

    if (!e.volumes().empty())
    {
        for (auto it = e.volumes().begin(); it != e.volumes().end(); ++it)
        {
            ed_interfaces::msg::Volume volume;
            volume.name = it->first;

            geo::CompositeShapeConstPtr const composite =
                std::dynamic_pointer_cast<const geo::CompositeShape>(it->second);
            if (composite)
            {
                const std::vector<std::pair<geo::ShapePtr, geo::Transform>>& shapes = composite->getShapes();
                for (const auto& shape : shapes)
                {
                    geo::ShapePtr const shape_tr(new geo::Shape());
                    geo::Transform const inv = shape.second.inverse();
                    shape_tr->setMesh(shape.first->getMesh().getTransformed(inv));

                    ed_interfaces::msg::SubVolume sub_volume;
                    convert(shape_tr, sub_volume);
                    sub_volume.center_point.header.frame_id = e.id().str();
                    volume.subvolumes.push_back(sub_volume);
                }
            }
            else
            {
                ed_interfaces::msg::SubVolume sub_volume;
                convert(it->second, sub_volume);
                volume.subvolumes.push_back(sub_volume);
            }
            msg.volumes.push_back(volume);
        }
    }
    else
    {
        msg.volumes.resize(0);
    }

    // Flags
    msg.flags.resize(0);
    for (const auto& it : e.flags())
        msg.flags.push_back(it);
}

// ------------------------------ FROM ROS ------------------------------

} // namespace ed

#endif
