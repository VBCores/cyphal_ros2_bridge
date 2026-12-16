#pragma once

#include <chrono>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <cyphal/async_api.hpp>

#include "_translate_msg.hpp"

namespace CyphalROS2 {

template <class Request, class Service, class Encode, class Decode>
rclcpp::ServiceBase::SharedPtr create_deferred_service(
    rclcpp::Node& node, const std::string& name, CyphalAsync& bus,
    CanardPortID port, CanardNodeID target, Encode encode, Decode decode
) {
    using Response = typename CyphalServiceTraits<Request>::Response;
    return node.create_service<Service>(name, [&bus, port, target, encode, decode, logger = node.get_logger()](
        std::shared_ptr<rclcpp::Service<Service>> service,
        std::shared_ptr<rmw_request_id_t> header,
        std::shared_ptr<typename Service::Request> input
    ) {
        // Keep the ROS request identity until poll() dispatches the Cyphal completion.
        auto reply = [service, header, input, decode, logger, port, target](
            const std::optional<Response>& result, RequestStatus status
        ) {
            typename Service::Response output{};
            if (result) {
                decode(*input, *result, output);
            } else {
                const char* reason;
                switch (status) {
                    case RequestStatus::Timeout: reason = "timeout"; break;
                    case RequestStatus::Busy: reason = "busy"; break;
                    case RequestStatus::Cancelled: reason = "cancelled"; break;
                    case RequestStatus::InvalidArgument: reason = "invalid request"; break;
                    case RequestStatus::InvalidResponse: reason = "invalid response"; break;
                    default: reason = "transport error"; break;
                }
                RCLCPP_WARN(logger, "%s: %s (node %u, port %u)",
                            service->get_service_name(), reason, target, port);
            }
            try {
                service->send_response(*header, output);
            } catch (const rclcpp::exceptions::RCLError& error) {
                RCLCPP_ERROR(logger, "%s: %s", service->get_service_name(), error.what());
            }
        };

        Request request{};
        if (!encode(input, request)) {
            reply(std::nullopt, RequestStatus::InvalidArgument);
            return;
        }
        bus.call_service(target, port, request, std::chrono::milliseconds(110)).then(std::move(reply));
    });
}

template <class Request, class Service>
rclcpp::ServiceBase::SharedPtr create_ros_service(
    rclcpp::Node& node, const std::string& name, CyphalAsync& bus, CanardPortID port, CanardNodeID target
) {
    using Response = typename CyphalServiceTraits<Request>::Response;
    return create_deferred_service<Request, Service>(node, name, bus, port, target,
        [](const auto& input, Request& request) {
            return translate_ros_msg(*input, request);
        },
        [](const auto&, const Response& response, typename Service::Response& output) {
            output = translate_cyphal_msg<const Response&, typename Service::Response>(response, nullptr);
        });
}

}
