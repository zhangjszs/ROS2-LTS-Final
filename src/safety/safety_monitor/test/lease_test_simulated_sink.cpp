// #107 software-only simulated command consumer. No publishers or actuator code.
#include <common_msgs/msg/huat_system_state.hpp>
#include <common_msgs/msg/huat_vehicle_cmd.hpp>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace {
void metadata(const rclcpp::MessageInfo& info) {
    const auto& rmw = info.get_rmw_message_info();
    constexpr char hex[] = "0123456789abcdef";
    std::cout << ",\"writer_gid\":\"";
    for (const auto byte : rmw.publisher_gid.data) {
        std::cout << hex[byte >> 4] << hex[byte & 0xf];
    }
    std::cout << "\",\"source_ns\":" << rmw.source_timestamp << ",\"received_ns\":" << rmw.received_timestamp
              << ",\"consumed_ns\":" << rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() << "}\n"
              << std::flush;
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
    rclcpp::spin(node);
    rclcpp::shutdown();
}
