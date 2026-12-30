#include "skidpad_planner_node.hpp"

#include <algorithm>
#include <cmath>
#include <common_msgs/msg/huat_tracklimits.hpp>

#include "interface_contract_qos.hpp"

namespace skidpad {

SkidpadPlannerNode::SkidpadPlannerNode(rclcpp::Node::SharedPtr node)
    : node_(node),
      empty_count_(0),
      car_x_(0.0),
      car_y_(0.0),
      car_theta_(0.0),
      path_reuse_(0.5),
      map_freshness_(0.5),
      state_freshness_(0.3) {
    node_->declare_parameter<int>("road_type", 1);
    node_->get_parameter("road_type", road_type_);
    node_->declare_parameter<std::string>("input_cone_map_topic", "/sensors/cones/fused");
    node_->get_parameter("input_cone_map_topic", input_topic_);
    node_->declare_parameter<std::string>("output_pathlimits_topic", "/planning/skidpad/pathlimits");
    node_->get_parameter("output_pathlimits_topic", output_topic_);
    node_->declare_parameter<std::string>("vehicle_state_topic", "/localization/vehicle_state");
    node_->get_parameter("vehicle_state_topic", vehicle_state_topic_);
    node_->declare_parameter<int>("max_empty_messages_before_warn", 5);
    node_->get_parameter("max_empty_messages_before_warn", max_empty_messages_);

    double center_margin, k_a, k_r, d_0, path_spacing, path_lookahead;
    int icp_max_iter;
    double icp_convergence;
    node_->declare_parameter<double>("center_margin", 0.3);
    node_->get_parameter("center_margin", center_margin);
    node_->declare_parameter<int>("icp_max_iterations", 20);
    node_->get_parameter("icp_max_iterations", icp_max_iter);
    node_->declare_parameter<double>("icp_convergence_threshold", 0.001);
    node_->get_parameter("icp_convergence_threshold", icp_convergence);
    node_->declare_parameter<double>("k_a", 0.5);
    node_->get_parameter("k_a", k_a);
    node_->declare_parameter<double>("k_r", 2.0);
    node_->get_parameter("k_r", k_r);
    node_->declare_parameter<double>("d_0", 2.0);
    node_->get_parameter("d_0", d_0);
    node_->declare_parameter<double>("path_station_spacing", 0.5);
    node_->get_parameter("path_station_spacing", path_spacing);
    node_->declare_parameter<double>("path_lookahead_distance", 20.0);
    node_->get_parameter("path_lookahead_distance", path_lookahead);

    int apf_max_iter;
    double apf_step_limit;
    node_->declare_parameter<int>("apf_max_iterations", 10);
    node_->get_parameter("apf_max_iterations", apf_max_iter);
    node_->declare_parameter<double>("apf_step_limit", 0.2);
    node_->get_parameter("apf_step_limit", apf_step_limit);
    node_->declare_parameter<double>("icp_rmse_limit", 0.3);
    node_->get_parameter("icp_rmse_limit", icp_rmse_limit_);

    double path_reuse_timeout = 0.5;
    double max_future_skew = 0.1;
    double state_timeout = 0.3;
    node_->declare_parameter<double>("path_reuse_timeout", 0.5);
    node_->get_parameter("path_reuse_timeout", path_reuse_timeout);
    node_->declare_parameter<double>("max_path_reuse_age_sec", path_reuse_timeout);
    node_->get_parameter("max_path_reuse_age_sec", path_reuse_timeout);
    node_->declare_parameter<double>("max_future_skew", 0.1);
    node_->get_parameter("max_future_skew", max_future_skew);
    node_->declare_parameter<double>("state_timeout", 0.3);
    node_->get_parameter("state_timeout", state_timeout);
    if (!std::isfinite(path_reuse_timeout) || path_reuse_timeout <= 0.0) {
        path_reuse_timeout = 0.5;
    }
    path_reuse_ = path_reuse::BoundedPathReuse(path_reuse_timeout, max_future_skew);
    map_freshness_ = path_reuse::MessageFreshness(path_reuse_timeout, max_future_skew);
    state_freshness_ = path_reuse::MessageFreshness(state_timeout, max_future_skew);

    IcpApfConfig planner_cfg;
    planner_cfg.center_margin = center_margin;
    planner_cfg.icp_max_iter = icp_max_iter;
    planner_cfg.icp_convergence = icp_convergence;
    planner_cfg.k_a = k_a;
    planner_cfg.k_r = k_r;
    planner_cfg.d_0 = d_0;
    planner_cfg.path_spacing = path_spacing;
    planner_cfg.path_lookahead = path_lookahead;
    planner_cfg.apf_max_iter = apf_max_iter;
    planner_cfg.apf_step_limit = apf_step_limit;
    const auto sanitized = SanitizeSkidpadConfig(planner_cfg);
    for (const auto& fix : sanitized.fixes) {
        RCLCPP_WARN(node_->get_logger(), "[skidpad_planner] 参数 %s 非法（%g），回退默认值 %g", fix.name, fix.bad_value,
                    fix.used_value);
    }
    planner_cfg = sanitized.cfg;
    center_margin_ = planner_cfg.center_margin;
    path_lookahead_ = planner_cfg.path_lookahead;
    planner_ = std::make_unique<IcpApfPlanner>(planner_cfg);

    cone_map_sub_ = node_->create_subscription<common_msgs::msg::HuatMap>(
        input_topic_, 1, [this](const common_msgs::msg::HuatMap::ConstSharedPtr msg) { OnConeMapMessage(msg); });
    car_state_sub_ = node_->create_subscription<common_msgs::msg::HuatCarstate>(
        vehicle_state_topic_, common_msgs::contract::makeQoS(common_msgs::contract::kQosState),
        [this](const common_msgs::msg::HuatCarstate::ConstSharedPtr msg) { OnCarStateMessage(msg); });
    path_limits_pub_ = node_->create_publisher<common_msgs::msg::HuatPathLimits>(
        output_topic_, common_msgs::contract::makeQoS(common_msgs::contract::kQosPath));

    RCLCPP_INFO(node_->get_logger(), "[skidpad_planner] Node initialized. road_type=%d", road_type_);
}

void SkidpadPlannerNode::Run() {
    rclcpp::spin(node_);
}

void SkidpadPlannerNode::CheckClock(std::int64_t now_ns) {
    if (!clock_.rewound(now_ns)) {
        return;
    }
    state_freshness_.reset();
    map_freshness_.reset();
    path_reuse_.Reset();
    empty_count_ = 0;
}

void SkidpadPlannerNode::OnCarStateMessage(const common_msgs::msg::HuatCarstate::ConstSharedPtr& msg) {
    const std::int64_t now_ns = node_->now().nanoseconds();
    CheckClock(now_ns);
    const std::int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (now_ns == 0 || !std::isfinite(msg->car_state.x) || !std::isfinite(msg->car_state.y) ||
        !std::isfinite(msg->car_state.theta) || !state_freshness_.accept(stamp_ns, now_ns)) {
        return;
    }
    std::lock_guard<std::mutex> lock(car_state_mutex_);
    car_x_ = msg->car_state.x;
    car_y_ = msg->car_state.y;
    car_theta_ = msg->car_state.theta;
}

void SkidpadPlannerNode::UpdateBaseLinkCoords(std::vector<common_msgs::msg::HuatCone>& cones) const {
    double cx, cy, ct;
    {
        std::lock_guard<std::mutex> lock(car_state_mutex_);
        cx = car_x_;
        cy = car_y_;
        ct = car_theta_;
    }
    const double cos_t = std::cos(-ct);
    const double sin_t = std::sin(-ct);
    for (auto& cone : cones) {
        const double dx = cone.position_global.x - cx;
        const double dy = cone.position_global.y - cy;
        cone.position_base_link.x = static_cast<float>(cos_t * dx - sin_t * dy);
        cone.position_base_link.y = static_cast<float>(sin_t * dx + cos_t * dy);
        cone.position_base_link.z = cone.position_global.z;
    }
}

geometry_msgs::msg::Point SkidpadPlannerNode::MakePoint(double x, double y, double z) {
    geometry_msgs::msg::Point point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

void SkidpadPlannerNode::PublishReusedPath(const std::vector<path_reuse::Point2D>& points) {
    if (points.empty() || !path_reuse_.CanReuse(node_->now().nanoseconds())) {
        PublishEmptyPathLimits();
        return;
    }
    common_msgs::msg::HuatPathLimits path_limits;
    path_limits.header.stamp = rclcpp::Time(path_reuse_.observation_stamp_ns());
    path_limits.header.frame_id = "base_link";
    for (const auto& point : points) {
        path_limits.path.push_back(MakePoint(point.x, point.y, 0.0));
    }
    path_limits.replan = false;
    path_limits_pub_->publish(path_limits);
}

void SkidpadPlannerNode::PublishEmptyPathLimits() {
    // 与当前 ROS1 一致：没有已接受地图时不发空路径，避免用本地时钟冒充源时间。
    if (!map_freshness_.hasAccepted()) {
        return;
    }
    common_msgs::msg::HuatPathLimits msg;
    msg.header.stamp = rclcpp::Time(map_freshness_.lastSourceNs());
    msg.header.frame_id = "base_link";
    msg.replan = false;
    path_limits_pub_->publish(msg);
}

void SkidpadPlannerNode::OnConeMapMessage(const common_msgs::msg::HuatMap::ConstSharedPtr& msg) {
    if (road_type_ != 1) {
        return;
    }

    const std::int64_t now_ns = node_->now().nanoseconds();
    CheckClock(now_ns);
    if (now_ns == 0) {
        return;
    }
    if (!state_freshness_.isFresh(now_ns)) {
        path_reuse_.Reset();
        PublishEmptyPathLimits();
        return;
    }
    std::vector<path_reuse::Point2D> reusable;
    if (path_reuse_.CanReuse(now_ns)) {
        std::lock_guard<std::mutex> lock(car_state_mutex_);
        reusable = path_reuse_.PointsInBaseLink(car_x_, car_y_, car_theta_);
    }
    if (std::none_of(reusable.begin(), reusable.end(),
                     [&](const auto& point) { return std::hypot(point.x, point.y) <= path_lookahead_ * 0.8; })) {
        reusable.clear();
    }
    const std::int64_t map_stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (!map_freshness_.accept(map_stamp_ns, now_ns)) {
        PublishReusedPath(reusable);
        return;
    }

    if (msg->cone.empty()) {
        ++empty_count_;
        PublishReusedPath(reusable);
        if (empty_count_ == max_empty_messages_ + 1) {
            RCLCPP_WARN(node_->get_logger(), "[skidpad_planner] Empty cone map for %d consecutive messages",
                        empty_count_);
        }
        return;
    }

    empty_count_ = 0;

    std::vector<common_msgs::msg::HuatCone> cones = msg->cone;
    cones.erase(std::remove_if(cones.begin(), cones.end(),
                               [&](const auto& cone) {
                                   const std::int64_t cone_stamp_ns = rclcpp::Time(cone.header.stamp).nanoseconds();
                                   return !path_reuse::IsCurrentObservation(cone_stamp_ns, map_stamp_ns) ||
                                          !std::isfinite(cone.position_global.x) ||
                                          !std::isfinite(cone.position_global.y);
                               }),
                cones.end());
    UpdateBaseLinkCoords(cones);

    std::vector<Point2D> prev_path_bl;
    for (const auto& point : reusable) {
        prev_path_bl.emplace_back(point.x, point.y);
    }

    std::vector<Point2D> path = planner_->GeneratePath(cones, prev_path_bl, icp_rmse_limit_);
    if (path.empty() || !planner_->last_generation_succeeded()) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[skidpad_planner] Failed to generate path");
        PublishReusedPath(reusable);
        return;
    }

    common_msgs::msg::HuatPathLimits path_limits;
    path_limits.header.stamp = msg->header.stamp;
    path_limits.header.frame_id = "base_link";
    for (const auto& point : path) {
        path_limits.path.push_back(MakePoint(point.x, point.y, 0.0));
    }
    for (const auto& cone : cones) {
        const double y = cone.position_base_link.y;
        if (y < -center_margin_) {
            path_limits.tracklimits.left.push_back(cone);
        } else if (y > center_margin_) {
            path_limits.tracklimits.right.push_back(cone);
        }
    }
    path_limits.replan = true;

    path_reuse::TimedPath stored;
    {
        std::lock_guard<std::mutex> lock(car_state_mutex_);
        stored.x = car_x_;
        stored.y = car_y_;
        stored.theta = car_theta_;
    }
    const double cos_theta = std::cos(stored.theta);
    const double sin_theta = std::sin(stored.theta);
    for (const auto& point : path) {
        stored.points_global.emplace_back(stored.x + cos_theta * point.x - sin_theta * point.y,
                                          stored.y + sin_theta * point.x + cos_theta * point.y);
    }
    if (path_reuse_.Store(stored, map_stamp_ns, node_->now().nanoseconds())) {
        path_limits_pub_->publish(path_limits);
    } else {
        PublishReusedPath(reusable);
    }
}

}  // namespace skidpad
