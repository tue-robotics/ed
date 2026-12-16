#ifndef ED_TF_PUBLISHER_PLUGIN_HPP_
#define ED_TF_PUBLISHER_PLUGIN_HPP_

#include <ed/plugin.hpp>

#include <memory>

namespace tf2_ros { class TransformBroadcaster; }

class TFPublisherPlugin : public ed::Plugin
{

public:
    TFPublisherPlugin();

    ~TFPublisherPlugin() override;

    void configure(tue::Configuration config) override;

    void initialize() override;

    void process(const ed::WorldModel& world, ed::UpdateRequest& req) override;

private:
    std::string root_frame_id_;

    // Exclude all ids starting with this value
    std::string exclude_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

#endif
