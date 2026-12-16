#ifndef ED_PROBE_CLIENT_HPP_
#define ED_PROBE_CLIENT_HPP_

#include <tue/serialization/archive.hpp>

#include <tue/config/configuration.hpp>

#include <rclcpp/rclcpp.hpp>
#include <tue_serialization_interfaces/srv/binary_service.hpp>

namespace ed
{

class ProbeClient
{

public:
    ProbeClient();

    virtual ~ProbeClient();

    void launchProbe(const std::string& probe_name, const std::string& lib);

    void configure(const tue::Configuration& config);

    bool process(tue::serialization::Archive& req, tue::serialization::Archive& res);

    [[nodiscard]]
    const std::string& probeName() const
    {
        return probe_name_;
    }

private:
    rclcpp::Node::SharedPtr node_;

    std::string probe_name_;

    rclcpp::Client<tue_serialization_interfaces::srv::BinaryService>::SharedPtr srv_probe_;
};

} // namespace ed

#endif
