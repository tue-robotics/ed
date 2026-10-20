#include "ed/server.hpp"

#include "ed/entity.hpp"
#include "ed/error_context.hpp"
#include "ed/init_data.hpp"
#include "ed/loop_usage_status.hpp"
#include "ed/plugin_container.hpp"
#include "ed/types.hpp"
#include "ed/world_model.hpp"

// Storing measurements to disk
#include "ed/io/filesystem/write.hpp"

#include "ed/serialization/serialization.hpp"

#include <boost/smart_ptr/make_shared_object.hpp>
#include <boost/thread/lock_types.hpp>
#include <boost/thread/pthread/mutex.hpp>
#include <geolib/datatypes.hpp>
#include <ios>
#include <iostream>
#include <map>
#include <ostream>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <sstream>
#include <string>
#include <tue/config/configuration.hpp>
#include <tue/config/loaders/yaml.hpp>
#include <tue/config/types.hpp>

#include <std_msgs/msg/string.hpp>

// tf2_ros::Buffer and TransformListener must be complete for make_shared.
#include <tf2_ros/buffer.h> // IWYU pragma: keep
#include <tf2_ros/transform_listener.h> // IWYU pragma: keep

#include <vector>

namespace ed
{

// ----------------------------------------------------------------------------------------------------

Server::Server(const rclcpp::Node::SharedPtr& node) :
    node_(node), world_model_(new WorldModel(&property_key_db_)), updater_(node)
{
    updater_.setHardwareID("none");

    tf_buffer_ = ed::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_buffer_const_ = ed::const_pointer_cast<const tf2_ros::Buffer>(tf_buffer_);
    tf_listener_ = ed::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_);
}

// ----------------------------------------------------------------------------------------------------

Server::~Server()
{
    ErrorContext const errc("Server", "destructor");
}

// ----------------------------------------------------------------------------------------------------

void Server::configure(tue::Configuration& config, bool /*reconfigure*/)
{
    ErrorContext const errc("Server", "configure");

    if (config.readArray("plugins"))
    {
        while (config.nextArrayItem())
        {
            std::string name;
            if (!config.value("name", name))
                return;

            bool enabled = true;
            config.value("enabled", enabled, tue::config::OPTIONAL);

            PluginContainerPtr plugin_container;

            auto const it_plugin = plugin_containers_.find(name);
            if (it_plugin == plugin_containers_.end())
            {
                // Plugin does not yet exist
                if (!enabled)
                {
                    // It is not enabled, so simply skip it
                    continue;
                }

                plugin_container = loadPlugin(name, config);
                if (plugin_container)
                    updater_.add(plugin_container->getLoopUsageStatus());
            }
            else
            {
                // Plugin already exists

                plugin_container = it_plugin->second;

                if (!enabled && plugin_container->isRunning())
                {
                    plugin_container->requestStop();
                    inactive_plugin_containers_[name] = plugin_container;
                    plugin_containers_.erase(name);
                    updater_.removeByName(name);
                    continue;
                }

                InitData init(property_key_db_, config);
                plugin_container->configure(init, true);
                updater_.add(plugin_container->getLoopUsageStatus());
            }

            if (config.hasError())
                return;

            if (enabled && plugin_container && !plugin_container->isRunning())
                plugin_container->runThreaded();

        } // end iterate plugins

        config.endArray();
    }

    if (config.value("world_name", world_name_, tue::config::OPTIONAL))
        initializeWorld();

    double stats_window = 0;
    if (config.value("stats_window", stats_window, tue::config::OPTIONAL))
    {
        if (auto const window = LoopUsageStatus::windowFromSeconds(stats_window))
            stats_window_ = *window;
        else
            config.addError("'stats_window' must be a positive number of seconds, got " + std::to_string(stats_window));
    }

    if (config.readArray("world"))
    {
        while (config.nextArrayItem())
        {
            ed::UpdateRequestPtr const req(new UpdateRequest);
            std::stringstream error;
            if (!model_loader_.create(config.data(), "", "", *req, error))
            {
                config.addError("Could not instantiate world object: " + error.str());
                continue;
            }

            // Create world model copy (shallow)
            boost::unique_lock<boost::mutex> ul(mutex_world_);
            WorldModelPtr const new_world_model = ed::make_shared<WorldModel>(*world_model_);

            new_world_model->update(*req);

            world_model_ = new_world_model;
            ul.unlock();
        }
    }
}

// ----------------------------------------------------------------------------------------------------

void Server::initialize()
{
    if (!pub_stats_)
    {
        pub_stats_ = node_->create_publisher<std_msgs::msg::String>("ed/stats", 10);
    }
}

// ----------------------------------------------------------------------------------------------------

void Server::reset(bool keep_all_shapes)
{
    ErrorContext const errc("Server", "reset");

    // Create init world request, such that we can check which entities we have to
    // keep in the world model
    UpdateRequestPtr const req_init_world(new UpdateRequest);
    std::stringstream error;
    if (!model_loader_.create("_root", world_name_, *req_init_world, error, true))
    {
        RCLCPP_ERROR_STREAM(node_->get_logger(), "[ED] Could not initialize world: " << error.str());
    }

    // Prepare deletion request
    UpdateRequestPtr const req_delete(new UpdateRequest);
    WorldModelConstPtr const wm = worldModel();
    for (const auto& it : *wm)
    {
        // Only remove entities that are NOT in the initial world model
        const ed::EntityConstPtr& e = it;

        if (e->id().str().starts_with("sergio") || e->id().str().starts_with("amigo") ||
            e->id().str().starts_with("hero")) // TODO: robocup hack
            continue;

        if (keep_all_shapes && e->visual())
            continue;

        if (!req_init_world->updated_entities.contains(e->id()))
            req_delete->removeEntity(it->id());
    }

    // Create world model copy
    boost::unique_lock<boost::mutex> ul(mutex_world_);
    WorldModelPtr const new_world_model = ed::make_shared<WorldModel>(*world_model_);

    // Apply the deletion request
    new_world_model->update(*req_init_world);
    new_world_model->update(*req_delete);

    // Swap to new world model
    world_model_ = new_world_model;
    ul.unlock();

    // Notify plugins
    for (auto& plugin_container : plugin_containers_)
    {
        const PluginContainerPtr& c = plugin_container.second;
        c->addDelta(req_init_world);
        c->addDelta(req_delete);
        c->setWorld(new_world_model);
    }
}

// ----------------------------------------------------------------------------------------------------

PluginContainerPtr Server::loadPlugin(const std::string& plugin_name, tue::Configuration config)
{
    ErrorContext const errc("Server loadPlugin", plugin_name.c_str());

    config.setErrorContext("While loading plugin '" + plugin_name + "': ");

    std::string plugin_type;
    if (!config.value("type", plugin_type))
        return nullptr;

    if (plugin_type.empty())
    {
        config.addError("Empty plugin type given.");
        return nullptr;
    }

    // Create a plugin container
    PluginContainerPtr container = ed::make_shared<PluginContainer>(node_, tf_buffer_const_);

    InitData init(property_key_db_, config);

    // Load the plugin
    if (!container->loadPlugin(plugin_name, plugin_type, init))
        return nullptr;

    // Add the plugin container
    plugin_containers_[plugin_name] = container;

    return container;
}

// ----------------------------------------------------------------------------------------------------

void Server::stepPlugins()
{
    ErrorContext const errc("Server", "stepPlugins");

    WorldModelPtr new_world_model;

    // collect and apply all update requests
    std::vector<PluginContainerPtr> plugins_with_requests;
    for (auto& plugin_container : plugin_containers_)
    {
        PluginContainerPtr const c = plugin_container.second;

        if (c->updateRequest())
        {
            if (!new_world_model)
            {
                // Create world model copy (shallow)
                boost::unique_lock<boost::mutex> const ul(mutex_world_);
                new_world_model = ed::make_shared<WorldModel>(*world_model_);
            }

            new_world_model->update(*c->updateRequest());
            plugins_with_requests.push_back(c);
        }
    }

    if (new_world_model)
    {
        // Set the new (updated) world
        for (auto& plugin_container : plugin_containers_)
        {
            const PluginContainerPtr& c = plugin_container.second;
            c->setWorld(new_world_model);
        }
        boost::unique_lock<boost::mutex> ul(mutex_world_);
        world_model_ = new_world_model;
        ul.unlock();

        // Clear the requests of all plugins that had requests (which flags them to continue processing)
        for (const auto& c : plugins_with_requests)
        {
            c->clearUpdateRequest();
        }
    }
}

// ----------------------------------------------------------------------------------------------------

void Server::update()
{
    ErrorContext const errc("Server", "update");

    // Create world model copy (shallow)
    boost::unique_lock<boost::mutex> ul(mutex_world_);
    WorldModelPtr const new_world_model = ed::make_shared<WorldModel>(*world_model_);
    ul.unlock();

    // Notify all plugins of the updated world model
    for (auto& plugin_container : plugin_containers_)
    {
        PluginContainerPtr const c = plugin_container.second;
        c->setWorld(new_world_model);
    }

    // Set the new (updated) world
    ul.lock();
    world_model_ = new_world_model;
    ul.unlock();
}

// ----------------------------------------------------------------------------------------------------

void Server::update(const ed::UpdateRequest& req)
{
    // Create world model copy (shallow)
    boost::unique_lock<boost::mutex> ul(mutex_world_);
    WorldModelPtr const new_world_model = ed::make_shared<WorldModel>(*world_model_);
    ul.unlock();

    // Update the world model
    new_world_model->update(req);

    // Notify all plugins of the updated world model
    for (auto& plugin_container : plugin_containers_)
    {
        PluginContainerPtr const c = plugin_container.second;
        c->setWorld(new_world_model);
    }

    // Set the new (updated) world
    ul.lock();
    world_model_ = new_world_model;
}

// ----------------------------------------------------------------------------------------------------

void Server::update(const std::string& update_str, std::string& error)
{
    // convert update string to update request
    tue::Configuration cfg;

    tue::config::loadFromYAMLString(update_str, cfg);

    if (cfg.hasError())
    {
        error = cfg.error();
        return;
    }

    // - - - - - - - - - Create update request from cfg - - - - - - - - -

    UpdateRequest req;

    if (cfg.readArray("entities"))
    {
        while (cfg.nextArrayItem())
        {
            std::string id;
            if (!cfg.value("id", id))
                continue;

            if (cfg.readGroup("pose"))
            {
                geo::Pose3D pose;

                if (!cfg.value("x", pose.t.x) || !cfg.value("y", pose.t.y) || !cfg.value("z", pose.t.z))
                    continue;

                double rx = 0;
                double ry = 0;
                double rz = 0;
                cfg.value("rx", rx, tue::config::OPTIONAL);
                cfg.value("ry", ry, tue::config::OPTIONAL);
                cfg.value("rz", rz, tue::config::OPTIONAL);

                pose.R.setRPY(rx, ry, rz);

                req.setPose(id, pose);

                cfg.endGroup();
            }
        }

        cfg.endArray();
    }

    // Check for errors
    if (cfg.hasError())
    {
        error = cfg.error();
        return;
    }

    // - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - - -

    // Create world model copy (shallow)
    boost::unique_lock<boost::mutex> ul(mutex_world_);
    WorldModelPtr const new_world_model = ed::make_shared<WorldModel>(*world_model_);
    ul.unlock();

    // Update the world model
    new_world_model->update(req);

    // Notify all plugins of the updated world model
    for (auto& plugin_container : plugin_containers_)
    {
        PluginContainerPtr const c = plugin_container.second;
        c->setWorld(new_world_model);
    }

    // Set the new (updated) world
    ul.lock();
    world_model_ = new_world_model;
}

// ----------------------------------------------------------------------------------------------------

void Server::initializeWorld()
{
    ed::UpdateRequestPtr const req(new UpdateRequest);
    std::stringstream error;
    if (!model_loader_.create("_root", world_name_, *req, error, true))
    {
        RCLCPP_ERROR_STREAM(node_->get_logger(), "[ED] Could not initialize world: " << error.str());
        return;
    }

    // Create world model copy (shallow)
    boost::unique_lock<boost::mutex> const ul(mutex_world_);
    WorldModelPtr const new_world_model = boost::make_shared<WorldModel>(*world_model_);

    new_world_model->update(*req);

    world_model_ = new_world_model;
}

// ----------------------------------------------------------------------------------------------------

void Server::storeEntityMeasurements(const std::string& path) const
{
    WorldModelConstPtr const wm = worldModel();
    for (const auto& e : *wm)
    {
        MeasurementConstPtr const msr = e->lastMeasurement();
        if (!msr)
            continue;

        std::string const filename = path + "/" + e->id().str();
        if (!write(filename, *msr))
        {
            std::cout << "Saving measurement failed." << '\n';
        }
    }
}

// ----------------------------------------------------------------------------------------------------

void Server::publishStatistics()
{
    ErrorContext const errc("Server", "publishStatistics");
    std::stringstream s;

    s << "[plugins]" << '\n';
    for (auto& plugin_container : plugin_containers_)
    {
        const PluginContainerPtr& p = plugin_container.second;

        LoopUsageStatus::LoopStats const stats = p->getLoopUsageStatus().getRecentLoopStats(stats_window_);

        s << "    " << p->name() << ": " << std::fixed << stats.usage * 100 << " % (" << stats.frequency
          << " hz, target " << std::defaultfloat << p->loopFrequency() << " hz)" << '\n';
    }

    std_msgs::msg::String msg;
    msg.data = s.str();

    pub_stats_->publish(msg);
    updater_.force_update();
}

} // namespace ed
