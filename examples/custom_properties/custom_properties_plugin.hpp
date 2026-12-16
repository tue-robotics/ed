#ifndef ED_EXAMPLES_CUSTOM_PROPERTIES_PLUGIN_HPP_
#define ED_EXAMPLES_CUSTOM_PROPERTIES_PLUGIN_HPP_

#include <ed/plugin.hpp>

#include <geolib/datatypes.hpp>

class CustomProperties : public ed::Plugin
{

public:
    CustomProperties();

    ~CustomProperties() override;

    void initialize(ed::InitData& init) override;

    void process(const ed::WorldModel& world, ed::UpdateRequest& req) override;

private:
    // Create a key for each entity property you want to acces. This key
    // will be used to access that property. Note that you should specify
    // the type of the property using templates

    // 'Pose' property key
    ed::PropertyKey<geo::Pose3D> k_pose_;

    // 'Counter' property key
    ed::PropertyKey<int> k_counter_;
};

#endif
