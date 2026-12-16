#ifndef ED_PLUGIN_HPP_
#define ED_PLUGIN_HPP_

#include <pluginlib/class_list_macros.hpp>
#define ED_REGISTER_PLUGIN(Derived) PLUGINLIB_EXPORT_CLASS(Derived, ed::Plugin)

#include <tue/config/configuration.hpp>

#include "ed/init_data.hpp"
#include "ed/types.hpp"

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include <vector>

namespace ed
{

struct PluginInput
{
    PluginInput(const WorldModel& world_, const std::vector<UpdateRequestConstPtr>& deltas_) :
        world(world_), deltas(deltas_)
    {
    }

    // Short-lived aggregate handed to a plugin for one cycle; it never outlives the call.
    // NOLINTBEGIN(cppcoreguidelines-avoid-const-or-ref-data-members)
    const WorldModel& world;
    const std::vector<UpdateRequestConstPtr>& deltas;
    // NOLINTEND(cppcoreguidelines-avoid-const-or-ref-data-members)
};

class Plugin
{

    friend class PluginContainer;

public:
    virtual ~Plugin() = default;

    // Old
    // Passed by value on purpose: each override navigates its own cursor into the config.
    // NOLINTNEXTLINE(performance-unnecessary-value-param)
    virtual void configure(tue::Configuration /*config*/) {}
    virtual void initialize() {}
    virtual void process(const WorldModel& /*world*/, UpdateRequest& /*req*/) {}

    // New
    virtual void initialize(InitData& /*init*/) {}
    virtual void process(const PluginInput& /*data*/, UpdateRequest& /*req*/) {}

    [[nodiscard]]
    const std::string& name() const
    {
        return name_;
    }

protected:
    TFBufferConstPtr tf_buffer_;

    //! Shared node handle, set by the PluginContainer before configure()/initialize()
    rclcpp::Node::SharedPtr node_;

private:
    std::string name_;
};

} // namespace ed

#endif
