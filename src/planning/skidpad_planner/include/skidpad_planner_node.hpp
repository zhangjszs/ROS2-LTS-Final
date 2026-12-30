#pragma once

#include <cmath>
#include <common_msgs/msg/huat_carstate.hpp>
#include <common_msgs/msg/huat_map.hpp>
#include <common_msgs/msg/huat_path_limits.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>

#include "icp_apf_planner.hpp"
#include "path_reuse.hpp"

namespace skidpad {

class SkidpadPlannerNode {
   public:
    SkidpadPlannerNode(rclcpp::Node::SharedPtr node);
    void Run();

   private:
    void OnConeMapMessage(const common_msgs::msg::HuatMap::ConstSharedPtr& msg);
    void OnCarStateMessage(const common_msgs::msg::HuatCarstate::ConstSharedPtr& msg);
    void PublishEmptyPathLimits();
    void PublishReusedPath(const std::vector<path_reuse::Point2D>& points);
    void CheckClock(std::int64_t now_ns);
    static geometry_msgs::msg::Point MakePoint(double x, double y, double z);
    void UpdateBaseLinkCoords(std::vector<common_msgs::msg::HuatCone>& cones) const;

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<common_msgs::msg::HuatMap>::SharedPtr cone_map_sub_;
    rclcpp::Subscription<common_msgs::msg::HuatCarstate>::SharedPtr car_state_sub_;
    rclcpp::Publisher<common_msgs::msg::HuatPathLimits>::SharedPtr path_limits_pub_;

    std::unique_ptr<IcpApfPlanner> planner_;

    int road_type_;
    std::string input_topic_;
    std::string output_topic_;
    std::string vehicle_state_topic_;
    int max_empty_messages_;
    int empty_count_;
    double center_margin_;
    double icp_rmse_limit_;

    double car_x_;
    double car_y_;
    double car_theta_;
    mutable std::mutex car_state_mutex_;

    double path_lookahead_;
    path_reuse::BoundedPathReuse path_reuse_;
    path_reuse::MessageFreshness map_freshness_;
    path_reuse::MessageFreshness state_freshness_;
    path_reuse::ClockEpoch clock_;
};

}  // namespace skidpad
