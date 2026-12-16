#include "node.h"

#include <fstream>
#include <iostream>
#include <cstdlib>
#include <cmath>

#include <cyphal/providers/LinuxCAN.h>
#include <cyphal/allocators/o1/o1_allocator.h>

#include <uavcan/node/Heartbeat_1_0.hpp>

#include "common.hpp"
#include "translators/translators.hpp"

using namespace CyphalROS2;
using namespace std::chrono_literals;

using HBeat = uavcan_node_Heartbeat_1_0;

BridgeNode::BridgeNode(const rclcpp::NodeOptions& options): Node("cyphal_bridge", options) {
    const std::string config_param_name = "config_file";
    declare_parameter(config_param_name, "");
    std::string config_file_name = this->get_parameter(config_param_name).as_string();
    RCLCPP_INFO_STREAM(get_logger(), "Using <" << config_file_name << ">");
    std::ifstream config_file_stream(config_file_name);
    config_json = json::parse(config_file_stream);

    const CanardNodeID node_id = config_json.at("node_id");
    const std::string& interface_name = config_json.at("interface");
    RCLCPP_INFO_STREAM(
        get_logger(),
        "Setting up cyphal with <node_id: " << +node_id << ", interface: " << interface_name << ">"
    );

    interface = CyphalAsync::create_heap<LinuxCAN, O1Allocator>(
        node_id,
        interface_name,
        1000,
        DEFAULT_CONFIG
    );
}

std::shared_ptr<BridgeNode> BridgeNode::create_bridge(const rclcpp::NodeOptions& options) {
    auto bridge_node = std::shared_ptr<BridgeNode>(new BridgeNode(options));

    for (const json& connection: bridge_node->config_json.at("connections")) {
        bridge_node->add_connection(connection);
    }
    bridge_node->hbeat_timer = bridge_node->create_wall_timer(1000ms, std::bind(&BridgeNode::hbeat_cb, bridge_node.get()));
    if (!bridge_node->ros_services.empty()) {
        bridge_node->poll_timer = bridge_node->create_wall_timer(1ms, [bus = bridge_node->interface] {
            bus->poll();
        });
    }
    bridge_node->interface->start_threads(50, AsyncDispatch::Manual);

    return bridge_node;
}

void BridgeNode::hbeat_cb() {
    static CanardTransferID hbeat_transfer_id = 0;

    HBeat heartbeat_msg{};
    heartbeat_msg.uptime = std::chrono::duration_cast<std::chrono::seconds>(
        std::chrono::steady_clock::now() - started_at).count();
    heartbeat_msg.health.value = uavcan_node_Health_1_0_NOMINAL;
    heartbeat_msg.mode.value = uavcan_node_Mode_1_0_OPERATIONAL;
    interface->send_msg<HBeat>(
        &heartbeat_msg,
        uavcan_node_Heartbeat_1_0_FIXED_PORT_ID_,
        &hbeat_transfer_id
    );
}

BridgeNode::~BridgeNode() {
    poll_timer.reset();
    hbeat_timer.reset();
    interface->stop_all_threads();
    ros_services.clear();
    ros_subscriptions.clear();
    cyphal_subscriptions.clear();

    if (interface->is_up()) {
        std::cout << "Processing last CAN TX messages. Deadline: +5s" << std::endl;
        uint64_t start = timeMillis();
        uint64_t now = start;
        while (interface->has_unsent_frames() && (now - start) < 5000) {
            interface->process_tx_once();
            now = timeMillis();
        }
        std::cout << "All messages processed" << std::endl;
    }
}

void BridgeNode::parsing_error(const std::string& error) {
    RCLCPP_FATAL_STREAM(get_logger(), "Parsing error! " << error);
    std::exit(1);
}

void BridgeNode::add_connection(const json& connection) {
    const std::string& type_id = connection.at("type");

    const auto& cyphal_info = connection.at("cyphal");
    const auto& ros_info = connection.at("ros");
    const std::string& ros_name = ros_info.at("name");
    const std::string ros_type_info = ros_info.value("type", "topic");
    const bool is_register = cyphal_info.contains("register");
    if (is_register && ros_type_info != "service") {
        parsing_error("cyphal.register requires ros.type=service");
    }
    if (is_register && (!cyphal_info.contains("node") || cyphal_info.contains("port") ||
                        ros_info.contains("direction"))) {
        parsing_error("Register requires cyphal.node and prohibits cyphal.port and ros.direction");
    }
    if (cyphal_info.contains("node") && (!cyphal_info.at("node").is_number_integer() ||
        cyphal_info.at("node") < 0 || cyphal_info.at("node") > CANARD_NODE_ID_MAX)) {
        parsing_error("Invalid Cyphal node ID");
    }
    const CanardNodeID other_node_id = cyphal_info.value("node", 0);
    CanardPortID read_port = 0;
    CanardPortID write_port = 0;
    if (cyphal_info.contains("port")) {
        const auto& port_info = cyphal_info.at("port");
        switch (port_info.type()) {
            case json::value_t::object:
                read_port = static_cast<CanardPortID>(port_info.at("read"));
                if (port_info.contains("write")) {
                    write_port = static_cast<CanardPortID>(port_info.at("write"));
                }
                else {
                    write_port = read_port;
                }
                break;
            default:
                read_port = write_port = static_cast<CanardPortID>(port_info);
        }
    }
    if (ros_type_info == "service") {
        // CyphalAsync subscribes lazily. Reject incompatible bindings at startup.
        const auto port = is_register ? CyphalServiceTraits<RegisterAccessRequest>::port_id : write_port;
        const auto& type = is_register ? "register" : type_id;
        const auto [it, inserted] = service_types.emplace(port, type);
        if (!inserted && it->second != type) {
            parsing_error("Conflicting Cyphal service types on port " + std::to_string(port));
        }
    }

    using namespace cyphal_ros2_bridge::srv;
    if (is_register) {
        const auto key = cyphal_info.at("register").get<std::string>();
        if (key.empty() || key.size() > uavcan_register_Name_1_0_name_ARRAY_CAPACITY_) {
            parsing_error("Register name must contain 1 to 255 bytes");
        }
        rclcpp::ServiceBase::SharedPtr service;
        if (type_id == "Boolean") {
            service = create_register<RegisterBoolean>(*this, ros_name, *interface, other_node_id, key);
        }
        else if (type_id == "Integer32") {
            service = create_register<RegisterInteger32>(*this, ros_name, *interface, other_node_id, key);
        }
        else if (type_id == "Float32") {
            service = create_register<RegisterFloat32>(*this, ros_name, *interface, other_node_id, key);
        }
        else if (type_id == "String") {
            service = create_register<RegisterString>(*this, ros_name, *interface, other_node_id, key);
        }
        else {
            parsing_error("Unsupported register type: " + type_id);
        }
        ros_services.push_back(service);
        return;
    }

    const bool is_single_topic = ros_info.value("is_single_topic", true);
    std::string ros_read_name, ros_write_name;
    ros_read_name = ros_write_name = ros_name;
    ROSType ros_type = ROSType::TOPIC;
    if (ros_type_info == "topic") {
        ros_type = ROSType::TOPIC;
    }
    else if (ros_type_info == "service") {
        ros_type = ROSType::SERVICE;
    }
    else {
        parsing_error("Unsupported ros.type: <" + ros_type_info + ">");
    }
    ROSDirection ros_direction;
    if (ros_type == ROSType::TOPIC) {
        ros_direction = ROSDirection::READ;
    }
    else {
        ros_direction = ROSDirection::WRITE;
    }
    if (ros_info.contains("direction")) {
        if (ros_type == ROSType::SERVICE) {
            parsing_error("Direction is not supported for ROS services");
        }

        const std::string& ros_direction_info = ros_info.at("direction");
        if (ros_direction_info == "write") {
            ros_direction = ROSDirection::WRITE;
        }
        else if (ros_direction_info == "read") {
            ros_direction = ROSDirection::READ;
        }
        else if (ros_direction_info == "bi") {
            ros_direction = ROSDirection::BI;
            if (!is_single_topic) {
                ros_read_name += "/read";
                ros_write_name += "/write";
            }
        }
        else {
            parsing_error("Unsupported ros.direction: <" + ros_direction_info + ">");
        }
    }

    RCLCPP_INFO_STREAM(
        get_logger(),
        "Creating connection with <type: " << type_id << ", "
        << "node_id: " << +other_node_id << ", "
        << "read_port: " << +read_port << ", write_port: " << + write_port << ", "
        << "ros_read_name: " << ros_read_name << ", " << "ros_write_name: " << ros_write_name << ", "
        << "ros_type: " << (ros_type == ROSType::TOPIC ? "topic" : "service") << ", "
        << "ros_direction: " << (
            ros_direction == ROSDirection::READ ?
                "read" :
                (ros_direction == ROSDirection::WRITE ? "write" : "bi")
        )
        << ">"
    );

    bool type_found = false;
    if (ros_type == ROSType::TOPIC) {
        if (ros_direction == ROSDirection::READ || ros_direction == ROSDirection::BI) {
            if (cyphal_subscriptions.count(read_port)) {
                cyphal_subscriptions[read_port]->add_listener(ros_read_name, other_node_id);
                type_found = true;
            }
            else {
                auto cyphal_sub = create_cyphal_to_ros_connector(
                    type_id,
                    get_shared(),
                    ros_read_name,
                    interface,
                    read_port,
                    other_node_id
                );
                if (cyphal_sub) {
                    cyphal_subscriptions.insert(std::make_pair(read_port, std::move(cyphal_sub)));
                    type_found = true;
                }
            }
        }
        if (ros_direction == ROSDirection::WRITE || ros_direction == ROSDirection::BI) {
            auto ros_sub = create_ros_to_cyphal_connector(
                type_id,
                get_shared(),
                ros_write_name,
                interface,
                write_port
            );
            if (ros_sub) {
                ros_subscriptions.push_back(ros_sub.value());
                type_found = true;
            }
            else {
                type_found = false;
            }
        }
    }
    else {
        rclcpp::ServiceBase::SharedPtr service;
        if (type_id == "HMI.Led") {
            service = create_ros_service<LEDServiceRequest, CallHMILed>(
                *this, ros_name, *interface, write_port, other_node_id);
        }
        else if (type_id == "HMI.Beeper") {
            service = create_ros_service<BeeperServiceRequest, CallHMIBeeper>(
                *this, ros_name, *interface, write_port, other_node_id);
        }
        else if (type_id == "Echo") {
            service = create_ros_service<EchoRequest, cyphal_ros2_bridge::srv::Echo>(
                *this, ros_name, *interface, write_port, other_node_id);
        }
        if (service) {
            ros_services.push_back(service);
            type_found = true;
        }
    }

    if (!type_found) {
        parsing_error("Match not found: <type: " + type_id + ", ros_type: " + ros_type_info + ">");
    }
}
