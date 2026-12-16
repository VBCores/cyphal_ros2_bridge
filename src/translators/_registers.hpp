#pragma once

#include <cyphal_ros2_bridge/srv/register_boolean.hpp>
#include <cyphal_ros2_bridge/srv/register_float32.hpp>
#include <cyphal_ros2_bridge/srv/register_integer32.hpp>
#include <cyphal_ros2_bridge/srv/register_string.hpp>

#include "_services.hpp"

namespace CyphalROS2 {

template <class Service>
rclcpp::ServiceBase::SharedPtr create_register(
    rclcpp::Node& node, const std::string& name, CyphalAsync& bus,
    CanardNodeID target, const std::string& key
) {
    using namespace cyphal_ros2_bridge::srv;
    // The full Access response carries the mutability and persistence flags exposed by ROS.
    return create_deferred_service<RegisterAccessRequest, Service>(
        node, name, bus, CyphalServiceTraits<RegisterAccessRequest>::port_id, target,
        [key](const auto& input, RegisterAccessRequest& request) {
            request.name.name.count = key.size();
            std::memcpy(request.name.name.elements, key.data(), key.size());
            if (!input->write) return true;

            auto& value = request.value;
            if constexpr (std::is_same_v<Service, RegisterString>) {
                if (input->value.size() > sizeof(value._string.value.elements)) return false;
                fill_register_string(value, input->value);
            } else if constexpr (std::is_same_v<Service, RegisterBoolean>) {
                fill_register_bit(value, input->value);
            } else if constexpr (std::is_same_v<Service, RegisterInteger32>) {
                fill_register_integer32(value, input->value);
            } else {
                static_assert(std::is_same_v<Service, RegisterFloat32>);
                fill_register_real32(value, input->value);
            }
            return true;
        },
        [](const auto& input, const RegisterAccessResponse& response, auto& output) {
            output.is_mutable = response._mutable;
            output.persistent = response.persistent;
            const auto& result = response.value;
            if constexpr (std::is_same_v<Service, RegisterString>) {
                if (!uavcan_register_Value_1_0_is_string_(&result)) return;
                output.value = uavcan_to_std(result._string);
            } else if constexpr (std::is_same_v<Service, RegisterBoolean>) {
                if (!uavcan_register_Value_1_0_is_bit_(&result) || result.bit.value.count != 1) return;
                output.value = result.bit.value.bitpacked[0] & 1U;
            } else if constexpr (std::is_same_v<Service, RegisterInteger32>) {
                if (!uavcan_register_Value_1_0_is_integer32_(&result) || result.integer32.value.count != 1) return;
                output.value = result.integer32.value.elements[0];
            } else {
                if (!uavcan_register_Value_1_0_is_real32_(&result) || result.real32.value.count != 1) return;
                output.value = result.real32.value.elements[0];
            }
            output.success = !input.write || output.is_mutable;
        });
}

}
