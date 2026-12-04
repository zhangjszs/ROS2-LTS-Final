// #107 software-only simulated command consumer. No publishers or actuator code.
#include <chrono>
#include <common_msgs/msg/huat_system_state.hpp>
#include <common_msgs/msg/huat_vehicle_cmd.hpp>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>
#include <sstream>
#include <string>
#include <string_view>

namespace {
template <typename Gid>
void print_gid(std::ostream& out, const Gid& gid) {
    constexpr char hex[] = "0123456789abcdef";
    for (const auto byte : gid) {
        out << hex[byte >> 4] << hex[byte & 0xf];
    }
}

void metadata(const rclcpp::MessageInfo& info) {
    const auto& rmw = info.get_rmw_message_info();
    std::cout << ",\"writer_gid\":\"";
    print_gid(std::cout, rmw.publisher_gid.data);
    std::cout << "\",\"source_ns\":" << rmw.source_timestamp << ",\"received_ns\":" << rmw.received_timestamp
              << ",\"consumed_ns\":" << rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() << "}\n"
              << std::flush;
}

// Passive independent graph observer; runs only in the explicitly opted-in audit.
std::string graph_snapshot(const rclcpp::Node& node) {
    std::ostringstream out;
    out << '{';
    bool first_topic = true;
    for (const auto* topic : {"/vehicle_command", "/system/state"}) {
        if (!first_topic) {
            out << ',';
        }
        first_topic = false;
        out << '"' << topic << "\":[";
        bool first_endpoint = true;
        for (const auto& ep : node.get_publishers_info_by_topic(topic)) {
            if (!first_endpoint) {
                out << ',';
            }
            first_endpoint = false;
            // ROS node names/namespaces and the RMW unknown sentinels contain no JSON escapes.
            out << "{\"name\":\"" << ep.node_name() << "\",\"namespace\":\"" << ep.node_namespace() << "\",\"gid\":\"";
            print_gid(out, ep.endpoint_gid());
            out << "\"}";
        }
        out << ']';
    }
    out << '}';
    return out.str();
}
}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>(
        "lease_test_simulated_sink", rclcpp::NodeOptions().enable_rosout(false).start_parameter_event_publisher(false));
    const auto command = node->create_subscription<common_msgs::msg::HuatVehicleCmd>(
        "/vehicle_command", 10, [](const common_msgs::msg::HuatVehicleCmd& msg, const rclcpp::MessageInfo& info) {
            std::cout << "{\"topic\":\"/vehicle_command\",\"pedal\":" << static_cast<int>(msg.pedal_ratio)
                      << ",\"brake\":" << static_cast<int>(msg.brake_force);
            metadata(info);
        });
    const auto state = node->create_subscription<common_msgs::msg::HuatSystemState>(
        "/system/state", 10, [](const common_msgs::msg::HuatSystemState& msg, const rclcpp::MessageInfo& info) {
            std::cout << "{\"topic\":\"/system/state\",\"task\":" << static_cast<int>(msg.task_state)
                      << ",\"can_drive\":" << (msg.can_drive ? "true" : "false");
            metadata(info);
        });
    std::string previous_graph;
    rclcpp::TimerBase::SharedPtr graph_timer;
    const auto* diagnostics = std::getenv("LEASE_GRAPH_DIAGNOSTICS");
    if (diagnostics != nullptr && std::string_view(diagnostics) == "1") {
        const rclcpp::VoidCallbackType observe = [source = node.get(), &previous_graph]() {
            const auto snapshot = graph_snapshot(*source);
            if (snapshot != previous_graph) {
                previous_graph = snapshot;
                std::cout << "{\"kind\":\"graph\",\"observer_wall_ns\":"
                          << rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() << ",\"topics\":" << snapshot << "}\n"
                          << std::flush;
            }
        };
        graph_timer = node->create_wall_timer(std::chrono::milliseconds(100), observe);
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
}
