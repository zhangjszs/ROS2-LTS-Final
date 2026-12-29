#include "straight_line_planner_node.hpp"

#include <algorithm>
#include <cmath>
#include <common_msgs/msg/huat_tracklimits.hpp>
#include <ranges>
#include <span>

// #22：锥桶左右分离与边界阈值判定 core（纯 std，无 ROS context）
#include "cone_boundary.h"
#include "straight_line_geom.h"

StraightLinePlannerNode::StraightLinePlannerNode(rclcpp::Node::SharedPtr node)
    : node_(node), empty_count_(0) {
    node_->declare_parameter<int>("road_type", 2);
    node_->get_parameter("road_type", road_type_);
    node_->declare_parameter<std::string>("input_cone_map_topic", "/sensors/cones/fused");
    node_->get_parameter("input_cone_map_topic", input_topic_);
    std::string vehicle_state_topic;
    node_->declare_parameter<std::string>("vehicle_state_topic", "/localization/vehicle_state");
    node_->get_parameter("vehicle_state_topic", vehicle_state_topic);
    node_->declare_parameter<std::string>("output_pathlimits_topic", "/planning/straight_line/pathlimits");
    node_->get_parameter("output_pathlimits_topic", output_topic_);
    node_->declare_parameter<int>("max_empty_messages_before_warn", 5);
    node_->get_parameter("max_empty_messages_before_warn", max_empty_messages_);
    node_->declare_parameter<double>("max_path_reuse_age_sec", 0.5);
    node_->get_parameter("max_path_reuse_age_sec", max_path_reuse_age_sec_);
    if (!std::isfinite(max_path_reuse_age_sec_) || max_path_reuse_age_sec_ <= 0.0)
        max_path_reuse_age_sec_ = 0.5;
    node_->declare_parameter<double>("state_timeout", 0.3);
    node_->get_parameter("state_timeout", state_timeout_sec_);
    if (!std::isfinite(state_timeout_sec_) || state_timeout_sec_ <= 0.0)
        state_timeout_sec_ = 0.3;
    node_->declare_parameter<double>("max_future_skew", 0.1);
    node_->get_parameter("max_future_skew", max_future_skew_sec_);
    if (!std::isfinite(max_future_skew_sec_) || max_future_skew_sec_ < 0.0)
        max_future_skew_sec_ = 0.1;
    node_->declare_parameter<double>("path_station_spacing", 0.5);
    node_->get_parameter("path_station_spacing", path_station_spacing_);
    node_->declare_parameter<double>("path_lookahead_distance", 30.0);
    node_->get_parameter("path_lookahead_distance", path_lookahead_distance_);
    node_->declare_parameter<double>("single_side_lookahead_distance", 10.0);
    node_->get_parameter("single_side_lookahead_distance", single_side_lookahead_distance_);
    node_->declare_parameter<double>("lane_half_width", 1.5);
    node_->get_parameter("lane_half_width", lane_half_width_);
    node_->declare_parameter<double>("plausibility_max_abs_slope", 0.3);
    node_->get_parameter("plausibility_max_abs_slope", plausibility_max_abs_slope_);
    // 最大允许宽度 = 2 * plausibility_max_intercept_diff_，FSAC 直线赛道实测约 4.5m，上限设为 6m
    node_->declare_parameter<double>("plausibility_max_intercept_diff", 3.0);
    node_->get_parameter("plausibility_max_intercept_diff", plausibility_max_intercept_diff_);
    node_->declare_parameter<int>("accumulate_max_cones", 20);
    node_->get_parameter("accumulate_max_cones", accumulate_max_cones_);
    // 积累的锥桶使用 position_base_link（车体系），车辆移动后旧坐标失效；0.5s 内漂移约 1-3m，可接受
    node_->declare_parameter<double>("accumulate_max_age_sec", 0.5);
    node_->get_parameter("accumulate_max_age_sec", accumulate_max_age_sec_);

    LineDetectorConfig cfg;
    node_->declare_parameter<double>("kCenterMargin", cfg.center_margin);
    node_->get_parameter("kCenterMargin", cfg.center_margin);
    node_->declare_parameter<double>("ransac_inlier_threshold", cfg.ransac_inlier_threshold);
    node_->get_parameter("ransac_inlier_threshold", cfg.ransac_inlier_threshold);
    node_->declare_parameter<int>("ransac_max_iterations", cfg.ransac_max_iter);
    node_->get_parameter("ransac_max_iterations", cfg.ransac_max_iter);
    node_->declare_parameter<double>("ransac_min_x_spread", cfg.ransac_min_x_spread);
    node_->get_parameter("ransac_min_x_spread", cfg.ransac_min_x_spread);
    node_->declare_parameter<double>("ransac_max_abs_slope", cfg.ransac_max_abs_slope);
    node_->get_parameter("ransac_max_abs_slope", cfg.ransac_max_abs_slope);
    node_->declare_parameter<int>("ransac_min_inliers", cfg.ransac_min_inliers);
    node_->get_parameter("ransac_min_inliers", cfg.ransac_min_inliers);
    node_->declare_parameter<double>("ransac_min_inlier_ratio", cfg.ransac_min_inlier_ratio);
    node_->get_parameter("ransac_min_inlier_ratio", cfg.ransac_min_inlier_ratio);

    node_->declare_parameter<bool>("enable_hough", cfg.enable_hough);
    node_->get_parameter("enable_hough", cfg.enable_hough);
    node_->declare_parameter<double>("hough_rho_resolution", cfg.hough_rho_resolution);
    node_->get_parameter("hough_rho_resolution", cfg.hough_rho_resolution);
    node_->declare_parameter<double>("hough_min_inlier_ratio", cfg.hough_min_inlier_ratio);
    node_->get_parameter("hough_min_inlier_ratio", cfg.hough_min_inlier_ratio);

    node_->declare_parameter<bool>("enable_temporal_filter", cfg.enable_temporal_filter);
    node_->get_parameter("enable_temporal_filter", cfg.enable_temporal_filter);
    node_->declare_parameter<double>("temporal_filter_alpha", cfg.temporal_filter_alpha);
    node_->get_parameter("temporal_filter_alpha", cfg.temporal_filter_alpha);
    node_->declare_parameter<double>("temporal_filter_jump_threshold", cfg.temporal_filter_jump_threshold);
    node_->get_parameter("temporal_filter_jump_threshold", cfg.temporal_filter_jump_threshold);
    node_->declare_parameter<double>("temporal_filter_intercept_jump", cfg.temporal_filter_intercept_jump);
    node_->get_parameter("temporal_filter_intercept_jump", cfg.temporal_filter_intercept_jump);
    node_->declare_parameter<int>("prev_max_age_frames", cfg.prev_max_age_frames);
    node_->get_parameter("prev_max_age_frames", cfg.prev_max_age_frames);

    // #84：核心边界参数清洗——非法值回退默认，并逐项 WARN（参数名 + 非法值 + 回退值）。
    // 拒绝帧会把配置错误伪装成“无路径”，故采回退默认 + WARN 保留帧连续。
    const slp_core::SanitizedConfig sanitized = slp_core::SanitizeLineDetectorConfig(cfg);
    for (const auto& fix : sanitized.fixes) {
        RCLCPP_WARN(node_->get_logger(), "[straight_line_planner] 参数 %s 非法（%g），回退默认值 %g", fix.name,
                    fix.bad_value, fix.used_value);
    }
    cfg = sanitized.cfg;
    center_margin_ = cfg.center_margin;

    line_detector_ = std::make_unique<LineDetector>(cfg);

    cone_map_sub_ = node_->create_subscription<common_msgs::msg::HuatMap>(
        input_topic_, 1, [this](const common_msgs::msg::HuatMap::ConstSharedPtr msg) { OnConeMapMessage(msg); });
    car_state_sub_ = node_->create_subscription<common_msgs::msg::HuatCarstate>(
        vehicle_state_topic, 1,
        [this](const common_msgs::msg::HuatCarstate::ConstSharedPtr msg) { OnCarStateMessage(msg); });
    path_limits_pub_ = node_->create_publisher<common_msgs::msg::HuatPathLimits>(output_topic_, 1);

    RCLCPP_INFO(node_->get_logger(),
                "[straight_line_planner] Initialized. road_type=%d, hough=%s, temporal_filter=%s, max|slope|=%.2f",
                road_type_, cfg.enable_hough ? "on" : "off", cfg.enable_temporal_filter ? "on" : "off",
                cfg.ransac_max_abs_slope);
}

void StraightLinePlannerNode::Run() {
    rclcpp::spin(node_);
}

geometry_msgs::msg::Point StraightLinePlannerNode::MakePoint(double x, double y, double z) {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    p.z = z;
    return p;
}

void StraightLinePlannerNode::PublishEmptyPathLimits() {
    if (!has_map_stamp_)
        return;
    common_msgs::msg::HuatPathLimits msg;
    msg.header.stamp = last_map_stamp_;
    msg.header.frame_id = "base_link";
    msg.replan = false;
    path_limits_pub_->publish(msg);
}

bool StraightLinePlannerNode::StateFresh(const rclcpp::Time& now) const {
    if (!has_car_state_ || !has_state_stamp_ || now < last_state_arrival_)
        return false;
    const double source_age = (now - last_state_stamp_).seconds();
    const double arrival_age = (now - last_state_arrival_).seconds();
    return source_age >= -max_future_skew_sec_ && source_age <= state_timeout_sec_ && arrival_age <= state_timeout_sec_;
}

bool StraightLinePlannerNode::MapStampAcceptable(const rclcpp::Time& stamp, const rclcpp::Time& now) const {
    if (stamp.nanoseconds() == 0)
        return false;
    const double age = (now - stamp).seconds();
    if (age < -max_future_skew_sec_ || age > max_path_reuse_age_sec_)
        return false;
    if (has_map_stamp_ && stamp <= last_map_stamp_)
        return false;
    return true;
}

void StraightLinePlannerNode::ProjectCone(common_msgs::msg::HuatCone& cone) const {
    double base_x = 0.0, base_y = 0.0;
    GlobalDeltaToBaseLink(cone.position_global.x - car_x_, cone.position_global.y - car_y_, car_theta_, &base_x,
                          &base_y);
    cone.position_base_link.x = static_cast<float>(base_x);
    cone.position_base_link.y = static_cast<float>(base_y);
}

bool StraightLinePlannerNode::IsBoundaryPlausible(const DetectedBoundaries& b) const {
    // #22：判定与阈值收敛到 slp_core::EvaluateBoundaryPlausibility（纯 std），节点仅保留逐条日志副作用。
    const slp_core::PlausibilityThresholds thresholds{plausibility_max_abs_slope_, plausibility_max_intercept_diff_};
    const slp_core::PlausibilityVerdict verdict = slp_core::EvaluateBoundaryPlausibility(b.left, b.right, thresholds);
    switch (verdict.issue) {
        case slp_core::PlausibilityIssue::LeftSlopeExceeds:
            RCLCPP_DEBUG(node_->get_logger(), "[straight_line_planner] Plausibility fail: left slope=%.3f > max=%.3f",
                         b.left.slope, plausibility_max_abs_slope_);
            break;
        case slp_core::PlausibilityIssue::RightSlopeExceeds:
            RCLCPP_DEBUG(node_->get_logger(), "[straight_line_planner] Plausibility fail: right slope=%.3f > max=%.3f",
                         b.right.slope, plausibility_max_abs_slope_);
            break;
        case slp_core::PlausibilityIssue::InterceptOrderViolated:
            RCLCPP_DEBUG(node_->get_logger(),
                         "[straight_line_planner] Plausibility fail: right_int=%.3f <= left_int=%.3f",
                         b.right.intercept, b.left.intercept);
            break;
        case slp_core::PlausibilityIssue::WidthOutOfRange:
            RCLCPP_DEBUG(node_->get_logger(),
                         "[straight_line_planner] Plausibility fail: width=%.3f out of [0.5, %.3f]",
                         b.right.intercept - b.left.intercept, 2.0 * plausibility_max_intercept_diff_);
            break;
        case slp_core::PlausibilityIssue::NotBothValid:
        case slp_core::PlausibilityIssue::None:
            break;
    }
    return verdict.plausible;
}

void StraightLinePlannerNode::BuildPathLimits(const DetectedBoundaries& boundaries,
                                              const std::vector<common_msgs::msg::HuatCone>& cones, double lookahead,
                                              const rclcpp::Time& observation_stamp,
                                              common_msgs::msg::HuatPathLimits& out) {
    out.header.stamp = observation_stamp;
    out.header.frame_id = "base_link";

    double x_start = 0.0;
    double x_end = lookahead;
    int num_stations = static_cast<int>((x_end - x_start) / path_station_spacing_) + 1;
    out.path.reserve(num_stations);

    bool has_left = boundaries.left.valid;
    bool has_right = boundaries.right.valid;

    for (int i = 0; i < num_stations; ++i) {
        double x = x_start + i * path_station_spacing_;
        double y_center;
        if (has_left && has_right) {
            double y_left = boundaries.left.YAt(x);
            double y_right = boundaries.right.YAt(x);
            y_center = (y_left + y_right) * 0.5;
        } else if (has_left) {
            // 左侧在 base_link 中为 -y -> 向右偏移 +lane_half_width 得到中心线
            y_center = boundaries.left.YAt(x) + lane_half_width_;
        } else if (has_right) {
            y_center = boundaries.right.YAt(x) - lane_half_width_;
        } else {
            y_center = 0.0;
        }
        out.path.push_back(MakePoint(x, y_center, 0.0));
    }

    out.tracklimits.left.clear();
    out.tracklimits.right.clear();
    // #22：左右分离与 LineDetector::ClusterCones 共用同一 core（保序拷贝 + 原排序）。
    const slp_core::ConeSideSplit split =
        slp_core::SplitConesBySide(std::span<const common_msgs::msg::HuatCone>{cones}, center_margin_);
    out.tracklimits.left.reserve(split.left.size());
    out.tracklimits.right.reserve(split.right.size());
    for (const auto i : split.left) {
        out.tracklimits.left.push_back(cones[i]);
    }
    for (const auto i : split.right) {
        out.tracklimits.right.push_back(cones[i]);
    }
    std::ranges::sort(out.tracklimits.left, {}, [](const auto& c) { return c.position_base_link.x; });
    std::ranges::sort(out.tracklimits.right, {}, [](const auto& c) { return c.position_base_link.x; });
    out.replan = true;
}

bool StraightLinePlannerNode::CanReuseLastPath(const rclcpp::Time& now) const {
    if (!has_last_valid_ || last_path_global_.empty() || now < last_arrival_stamp_)
        return false;
    const double observation_age = (now - last_observation_stamp_).seconds();
    const double arrival_age = (now - last_arrival_stamp_).seconds();
    return std::isfinite(observation_age) && observation_age >= -max_future_skew_sec_ &&
           observation_age <= max_path_reuse_age_sec_ && arrival_age <= max_path_reuse_age_sec_;
}

bool StraightLinePlannerNode::StoreValidPath(const common_msgs::msg::HuatPathLimits& path,
                                             const rclcpp::Time& observation_stamp, const rclcpp::Time& arrival_stamp) {
    std::lock_guard<std::mutex> lock(car_state_mutex_);
    if (path.path.empty() || !has_car_state_)
        return false;
    const double age = (arrival_stamp - observation_stamp).seconds();
    if (!std::isfinite(age) || age > max_path_reuse_age_sec_ || age < -max_future_skew_sec_)
        return false;
    if (has_last_valid_ && observation_stamp <= last_observation_stamp_)
        return false;
    const double cos_theta = std::cos(car_theta_);
    const double sin_theta = std::sin(car_theta_);
    last_path_global_.clear();
    last_path_global_.reserve(path.path.size());
    for (const auto& point : path.path) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
            last_path_global_.clear();
            return false;
        }
        last_path_global_.push_back(MakePoint(car_x_ + cos_theta * point.x - sin_theta * point.y,
                                              car_y_ + sin_theta * point.x + cos_theta * point.y, 0.0));
    }
    last_observation_stamp_ = observation_stamp;
    last_arrival_stamp_ = arrival_stamp;
    has_last_valid_ = true;
    return true;
}

void StraightLinePlannerNode::PublishReusedPath() {
    const rclcpp::Time now = node_->now();
    if (!CanReuseLastPath(now) || !StateFresh(now)) {
        has_last_valid_ = false;
        last_path_global_.clear();
        PublishEmptyPathLimits();
        return;
    }
    double x = 0.0, y = 0.0, theta = 0.0;
    {
        std::lock_guard<std::mutex> lock(car_state_mutex_);
        x = car_x_;
        y = car_y_;
        theta = car_theta_;
    }
    const double cos_theta = std::cos(theta);
    const double sin_theta = std::sin(theta);
    common_msgs::msg::HuatPathLimits path;
    path.header.stamp = last_observation_stamp_;
    path.header.frame_id = "base_link";
    path.replan = false;
    for (const auto& point : last_path_global_) {
        const double dx = point.x - x;
        const double dy = point.y - y;
        path.path.push_back(MakePoint(cos_theta * dx + sin_theta * dy, -sin_theta * dx + cos_theta * dy, 0.0));
    }
    path_limits_pub_->publish(path);
}

void StraightLinePlannerNode::TrimConeAccumulator(const rclcpp::Time& now) {
    while (!cone_accumulator_.empty() && (now - cone_accumulator_.front().stamp).seconds() > accumulate_max_age_sec_) {
        cone_accumulator_.pop_front();
    }
    while (static_cast<int>(cone_accumulator_.size()) > accumulate_max_cones_) {
        cone_accumulator_.pop_front();
    }
}

void StraightLinePlannerNode::OnCarStateMessage(const common_msgs::msg::HuatCarstate::ConstSharedPtr& msg) {
    const rclcpp::Time now = node_->now();
    const rclcpp::Time stamp(msg->header.stamp);
    if (!std::isfinite(msg->car_state.x) || !std::isfinite(msg->car_state.y) || !std::isfinite(msg->car_state.theta) ||
        !std::isfinite(msg->v))
        return;
    const double age = (now - stamp).seconds();
    if (stamp.nanoseconds() == 0 || age < -max_future_skew_sec_ || age > state_timeout_sec_)
        return;
    if (has_state_stamp_ && stamp <= last_state_stamp_)
        return;
    std::lock_guard<std::mutex> lock(car_state_mutex_);
    car_x_ = msg->car_state.x;
    car_y_ = msg->car_state.y;
    car_theta_ = msg->car_state.theta;
    has_car_state_ = true;
    last_state_stamp_ = stamp;
    last_state_arrival_ = now;
    has_state_stamp_ = true;
}

void StraightLinePlannerNode::OnConeMapMessage(const common_msgs::msg::HuatMap::ConstSharedPtr& msg) {
    if (road_type_ != 2)
        return;
    const rclcpp::Time now = node_->now();
    const rclcpp::Time map_stamp(msg->header.stamp);
    if (!StateFresh(now)) {
        has_last_valid_ = false;
        last_path_global_.clear();
        PublishEmptyPathLimits();
        return;
    }
    if (!MapStampAcceptable(map_stamp, now)) {
        PublishReusedPath();
        return;
    }
    last_map_stamp_ = map_stamp;
    has_map_stamp_ = true;

    if (msg->cone.empty()) {
        ++empty_count_;
        if (empty_count_ == max_empty_messages_ + 1)
            RCLCPP_WARN(node_->get_logger(), "[straight_line_planner] Empty cone map for %d consecutive messages",
                        empty_count_);
        line_detector_->Detect({});
        PublishReusedPath();
        return;
    }
    empty_count_ = 0;
    if (!CanReuseLastPath(now))
        line_detector_->Reset();

    std::vector<common_msgs::msg::HuatCone> current;
    std::vector<common_msgs::msg::HuatCone> accumulated;
    {
        std::lock_guard<std::mutex> lock(car_state_mutex_);
        for (auto cone : msg->cone) {
            const rclcpp::Time cone_stamp(cone.header.stamp);
            const bool current_observation = cone_stamp.nanoseconds() == 0 || cone_stamp == map_stamp;
            if (!current_observation || !std::isfinite(cone.position_global.x) || !std::isfinite(cone.position_global.y))
                continue;
            ProjectCone(cone);
            current.push_back(cone);
            const auto prior = std::find_if(cone_accumulator_.begin(), cone_accumulator_.end(),
                                            [&](const ConeEntry& entry) { return entry.cone.id == cone.id; });
            if (prior != cone_accumulator_.end())
                cone_accumulator_.erase(prior);
            cone_accumulator_.push_back({cone, map_stamp});
        }
        TrimConeAccumulator(map_stamp);
        for (auto entry : cone_accumulator_) {
            ProjectCone(entry.cone);
            accumulated.push_back(entry.cone);
        }
    }

    DetectedBoundaries boundaries = line_detector_->Detect(accumulated, &current);
    // 时序保持不能单独生成一条新路径。没有本帧观测的一侧直接视为无效。
    if (!boundaries.left_observed)
        boundaries.left = LineParams();
    if (!boundaries.right_observed)
        boundaries.right = LineParams();
    const bool plausible = IsBoundaryPlausible(boundaries);
    const bool single_side_ok =
        slp_core::IsSingleSideUsable(boundaries.left, boundaries.right, plausibility_max_abs_slope_);
    if (!plausible && !single_side_ok) {
        PublishReusedPath();
        return;
    }

    common_msgs::msg::HuatPathLimits path_limits;
    BuildPathLimits(boundaries, current, plausible ? path_lookahead_distance_ : single_side_lookahead_distance_, map_stamp,
                    path_limits);
    if (StoreValidPath(path_limits, map_stamp, node_->now()))
        path_limits_pub_->publish(path_limits);
    else
        PublishReusedPath();
}
