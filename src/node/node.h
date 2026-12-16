#pragma once

#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include <json.hpp>

#include <cyphal/async_api.hpp>
#include <cyphal/subscriptions/subscription.h>

#include "common.hpp"

using json = nlohmann::json;

namespace CyphalROS2 {

enum class ROSType {
    TOPIC,
    SERVICE
};

enum class ROSDirection {
    READ,
    WRITE,
    BI
};

class BridgeNode : public rclcpp::Node {
private:
    const std::chrono::steady_clock::time_point started_at = std::chrono::steady_clock::now();
    json config_json;
    std::shared_ptr<CyphalAsync> interface;

    rclcpp::TimerBase::SharedPtr hbeat_timer, poll_timer;

    std::map<CanardPortID, std::unique_ptr<IMultipleListener>> cyphal_subscriptions;
    std::map<CanardPortID, std::string> service_types;
    std::vector<rclcpp::ServiceBase::SharedPtr> ros_services;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> ros_subscriptions;

    void add_connection(const json& connection);
    void hbeat_cb();
    void parsing_error(const std::string& error);

    BridgeNode(const rclcpp::NodeOptions& options);

public:
    std::shared_ptr<BridgeNode> get_shared() {
        return std::static_pointer_cast<BridgeNode>(shared_from_this());
    }
    static std::shared_ptr<BridgeNode> create_bridge(const rclcpp::NodeOptions& options);
    ~BridgeNode();
};

}
