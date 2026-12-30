#include "pure_pursuit/pure_pursuit_controller.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <ranges>
#include <utility>
#include <vector>

#include "interface_contract.h"        // #14/#29：target_speeds 有效性 + 参考速度选择集中判定
#include "interface_contract_qos.hpp"  // #14：stop 锁存 QoS 由契约单一来源构造
#include "pure_pursuit/pp_math.h"
#include "pure_pursuit/throttle_controller.h"  // #22：纵向油门控制律 core

using std::vector;
constexpr double kPi = std::numbers::pi_v<double>;

namespace {
// #15：由参数构造纵向标定层。PP 统一的是**制动指令字节**（急停/软停）与标定版本；
// 油门侧仍用 algorithm.throttle 的电流/百分比表（不经加速度域），待台架标定后再接。
common_msgs::vehicle::ActuatorCalibration makeActuatorCalibration(const PurePursuitParams& p) {
    common_msgs::vehicle::ActuatorCalibration cal;
    cal.max_accel = p.actuator.max_accel;
    cal.max_decel = p.actuator.max_decel;
    cal.pedal_full_scale = p.actuator.pedal_full_scale;
    cal.emergency_brake_raw = p.actuator.emergency_brake_raw;
    cal.soft_brake_raw = p.actuator.soft_brake_raw;
    cal.calibration_version = p.actuator.calibration_version;
    return cal;
}
}  // namespace

PurePursuitController::PurePursuitController(rclcpp::Node::SharedPtr node)
    : node_(node),
      params_(node),
      // 声明顺序保证 actuator_calib_ 先于 input_guard_ 初始化，守卫层直接拿到已 clamp 的字节。
      actuator_calib_(makeActuatorCalibration(params_)),
      input_guard_(params_.safety.state_timeout, params_.safety.path_timeout, actuator_calib_.emergencyBrakeRaw(),
                   actuator_calib_.softBrakeRaw()),
      path_freshness_(params_.safety.path_timeout, params_.safety.max_future_skew),
      state_freshness_(params_.safety.state_timeout, params_.safety.max_future_skew) {
    RCLCPP_INFO(node_->get_logger(), "[pure_pursuit] actuator calibration=%s (emergency_brake=%u, soft_brake=%u)",
                actuator_calib_.calibration_version.c_str(), static_cast<unsigned>(actuator_calib_.emergencyBrakeRaw()),
                static_cast<unsigned>(actuator_calib_.softBrakeRaw()));
    // 转向编码统一走 common_msgs::vehicle::SteeringCalibration（issue #2），不再硬编码零位/比例
    steering_calib_ = common_msgs::vehicle::SteeringCalibration{
        .neutral = static_cast<double>(params_.algorithm.steering.mapping.neutral),
        .units_per_degree = params_.algorithm.steering.mapping.units_per_degree,
        .min_raw = static_cast<double>(params_.algorithm.steering.mapping.min_raw),
        .max_raw = static_cast<double>(params_.algorithm.steering.mapping.max_raw),
    };
    // #38：误配标定（NaN / 上下限写反 / units<=0 / 超字节宽度）不再静默生效：编解码层会取
    // 安全域规整值继续跑（不崩、不产出满舵），但启动时必须明确报错，避免参数错误被掩盖。
    if (!steering_calib_.isConfigValid()) {
        RCLCPP_ERROR(node_->get_logger(),
                     "[pure_pursuit] steering mapping 配置非法（需四字段有限、0<units、min_raw<=max_raw 且落在 "
                     "[0,255]）: neutral=%g units_per_degree=%g min_raw=%g max_raw=%g；已按安全域规整，请修正参数",
                     steering_calib_.neutral, steering_calib_.units_per_degree, steering_calib_.min_raw,
                     steering_calib_.max_raw);
    }
    steering_ = steering_calib_.neutralRaw();
    encoder_ = VehicleCommandEncoder(steering_);
    pedal_ratio_ = 0;
    racing_num_ = params_.system.racing_num;
    racing_status_ = 1;

    pub_finall_cmd_ = node_->create_publisher<common_msgs::msg::HuatVehicleCmd>(params_.topics.vehicle_command, 1);
    latency_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(params_.topics.latency, 10);
    dropped_commands_pub_ = node_->create_publisher<std_msgs::msg::UInt64>(params_.topics.dropped_commands, 10);
    sub_ = node_->create_subscription<common_msgs::msg::HuatCarstate>(
        params_.topics.vehicle_state, 1,
        [this](const common_msgs::msg::HuatCarstate::ConstSharedPtr& msg) { OnCarStateMessage(msg); });
    sub_path_ = node_->create_subscription<common_msgs::msg::HuatPathLimits>(
        params_.topics.path, 1,
        [this](const common_msgs::msg::HuatPathLimits::ConstSharedPtr& msg) { OnPathLimitsMessage(msg); });
    const auto stop_qos = common_msgs::contract::makeQoS(common_msgs::contract::kQosStop);
    sub_stop_ = node_->create_subscription<common_msgs::msg::HuatStop>(
        params_.topics.stop, stop_qos,
        [this](const common_msgs::msg::HuatStop::ConstSharedPtr& msg) { OnStopMessage(msg); });

    RCLCPP_INFO(node_->get_logger(),
                "[pure_pursuit] Topics: state=%s path=%s stop=%s cmd=%s latency=%s rate=%.1fHz startup_delay=%.2fs",
                params_.topics.vehicle_state.c_str(), params_.topics.path.c_str(), params_.topics.stop.c_str(),
                params_.topics.vehicle_command.c_str(), params_.topics.latency.c_str(), params_.system.control_rate,
                params_.system.startup_delay);

    diag_updater_ = std::make_shared<diagnostic_updater::Updater>(node_);
    diag_updater_->add("Pure Pursuit Health", this, &PurePursuitController::DiagnoseHealth);
    diag_updater_->setHardwareID("pure_pursuit");
}

void PurePursuitController::DiagnoseHealth(diagnostic_updater::DiagnosticStatusWrapper& stat) {
    double latency_ms = last_latency_ * 1000;
    if (last_latency_ < 0) {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::STALE, "No path received yet");
    } else if (last_latency_ > 0.1) {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "High latency");
    } else if (stop_requested_) {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Emergency stop active");
    } else {
        stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Running");
    }
    stat.add("Latency (ms)", latency_ms);
    stat.add("Current speed", current_speed_);
    stat.add("Steering", steering_);
    stat.add("Path mode", path_mode_);
    stat.add("Stop requested", stop_requested_);
}

void PurePursuitController::CheckClock(const rclcpp::Time& now) {
    if (!clock_.rewound(now)) {
        return;
    }
    state_freshness_.reset();
    path_freshness_.reset();
    refx_.clear();
    refy_.clear();
    ref_speeds_.clear();
    has_explicit_speeds_ = false;
    last_goal_idx_ = -1;
    last_latency_ = -1.0;
    RCLCPP_WARN(node_->get_logger(), "[pure_pursuit] ROS clock moved backwards; waiting for fresh inputs");
}

void PurePursuitController::OnPathLimitsMessage(const common_msgs::msg::HuatPathLimits::ConstSharedPtr& msgs) {
    const rclcpp::Time now = node_->now();
    CheckClock(now);
    if (now.nanoseconds() == 0) {
        return;
    }
    const rclcpp::Time stamp(msgs->header.stamp);
    if (msgs->path.empty()) {
        if (path_freshness_.acceptEmpty(stamp, now)) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "[pure_pursuit] Received empty path, clearing reference");
            refx_.clear();
            refy_.clear();
            ref_speeds_.clear();
            has_explicit_speeds_ = false;
            last_goal_idx_ = -1;
        }
        return;
    }
    const auto rejection = path_freshness_.validate(stamp, now);
    const bool in_base_link = pp_math::isBaseLinkFrame(msgs->header.frame_id);
    const bool reprojected = !msgs->replan && in_base_link && path_in_base_link_ && !refx_.empty() &&
                             rejection == common_msgs::FreshnessRejection::DUPLICATE;
    if (rejection != common_msgs::FreshnessRejection::NONE && !reprojected) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] Rejecting path: %s (stamp=%.3f now=%.3f)",
                             common_msgs::FreshnessRejectionReason(rejection), stamp.seconds(), now.seconds());
        return;
    }
    if (!common_msgs::HasFinitePath(msgs->path)) {
        return;
    }
    if (!reprojected) {
        path_freshness_.acceptValid(stamp, now);
    }
    path_in_base_link_ = in_base_link;
    refx_.clear();
    refy_.clear();
    ref_speeds_.clear();
    last_goal_idx_ = -1;
    for (const auto& pt : msgs->path) {
        refx_.push_back(pt.x);
        refy_.push_back(pt.y);
    }
    has_explicit_speeds_ =
        common_msgs::contract::targetSpeedsEffective(std::span<const double>{msgs->target_speeds}, msgs->path.size());
    for (double speed : msgs->target_speeds) {
        ref_speeds_.push_back(speed);
    }
    path_mode_++;

    const double stamp_age = (now - stamp).seconds();
    last_latency_ = stamp_age;
    if (last_latency_ > 0.1) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                             "[pure_pursuit] High latency: %.0f ms (threshold: 100 ms)", last_latency_ * 1000);
    }

    std_msgs::msg::Float64MultiArray arr;
    arr.data = {last_latency_ * 1000.0};
    latency_pub_->publish(arr);
}

void PurePursuitController::OnCarStateMessage(const common_msgs::msg::HuatCarstate::ConstSharedPtr& msgs) {
    const rclcpp::Time now = node_->now();
    CheckClock(now);
    if (now.nanoseconds() == 0 || !std::isfinite(msgs->v) || !std::isfinite(msgs->car_state.x) ||
        !std::isfinite(msgs->car_state.y) || !std::isfinite(msgs->car_state.theta)) {
        return;
    }
    common_msgs::FreshnessRejection rejection;
    const rclcpp::Time stamp(msgs->header.stamp);
    if (!state_freshness_.accept(stamp, now, &rejection)) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] Rejecting vehicle state: %s (stamp=%.3f now=%.3f)",
                             common_msgs::FreshnessRejectionReason(rejection), stamp.seconds(), now.seconds());
        return;
    }
    geometry_msgs::msg::Pose pose;
    pose.position.x = msgs->car_state.x;
    pose.position.y = msgs->car_state.y;
    pose.position.z = 0;
    tf2::Quaternion qAux;
    qAux.setRPY(0.0, 0.0, msgs->car_state.theta);
    pose.orientation = tf2::toMsg(qAux);
    tf2::fromMsg(pose, this->localTf_);
    this->localTf_ = this->localTf_.inverse();

    current_x_ = msgs->car_state.x;
    current_y_ = msgs->car_state.y;
    current_speed_ = msgs->v;
}

void PurePursuitController::OnStopMessage(const common_msgs::msg::HuatStop::ConstSharedPtr& msgs) {
    if (msgs->stop && !stop_requested_) {
        RCLCPP_WARN(node_->get_logger(), "[pure_pursuit] Stop signal received, executing emergency brake");
        stop_requested_ = true;
    } else if (!msgs->stop && stop_requested_) {
        RCLCPP_INFO(node_->get_logger(), "[pure_pursuit] Stop signal cleared, resuming control");
        stop_requested_ = false;
    }
}

double PurePursuitController::EstimatePathCurvature(int idx) const {
    return pp_math::estimateCurvature(refx_, refy_, idx);
}

int PurePursuitController::GetGoalIndex() {
    if (refx_.empty())
        return -1;

    const int n = static_cast<int>(refx_.size());
    const int base_window = params_.algorithm.path_search.search_window;
    const int max_window = params_.algorithm.path_search.search_window_max;
    const int backtrack = params_.algorithm.path_search.backtrack_window;
    int kappa_idx = pp_math::clampKappaIdx(last_goal_idx_ < 0 ? 1 : last_goal_idx_, n);
    double kappa_cur = EstimatePathCurvature(kappa_idx);
    double blend = std::min(1.0, kappa_cur / 0.5);
    int window = static_cast<int>(base_window + blend * (max_window - base_window));
    const int search_start = (last_goal_idx_ < 0) ? 0 : std::max(0, last_goal_idx_ - backtrack);
    const int search_end = (last_goal_idx_ < 0) ? n : std::min(last_goal_idx_ + window, n);
    const double cx = path_in_base_link_ ? 0.0 : current_x_;
    const double cy = path_in_base_link_ ? 0.0 : current_y_;

    pp_math::NearestIndexResult nearest = pp_math::findNearestIndex(refx_, refy_, cx, cy, search_start, search_end);
    if (nearest.idx < 0)
        return -1;

    const double max_ct = params_.algorithm.path_search.max_crosstrack_m;
    if (max_ct > 0.0 && nearest.dist_sq > max_ct * max_ct) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] Crosstrack %.2fm exceeds limit %.2fm, refusing goal",
                             std::sqrt(nearest.dist_sq), max_ct);
        return -1;
    }
    last_goal_idx_ = nearest.idx;
    return nearest.idx;
}

int PurePursuitController::GetLookaheadIndices(int current_idx, double lookahead, std::span<const double> refx,
                                               std::span<const double> refy) {
    int idx = pp_math::findLookaheadIndex(refx, refy, current_idx, lookahead);
    if (idx >= 0 && idx < static_cast<int>(refx.size()))
        RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Lookahead point: x=%f y=%f", refx[idx], refy[idx]);
    return idx;
}

void PurePursuitController::ComputeControlCommand(common_msgs::msg::HuatControlCommand& cmd,
                                                  common_msgs::msg::HuatVehicleCmd& finall_cmd) {
    const rclcpp::Time now = node_->now();
    CheckClock(now);
    const rclcpp::Time state_reference = std::min(state_freshness_.lastSource(), state_freshness_.lastArrival());
    const auto& last_valid_path = path_freshness_.lastValid();
    const rclcpp::Time path_reference = std::min(last_valid_path.lastSource(), last_valid_path.lastArrival());
    GuardResult guard = input_guard_.check(now, state_reference, path_reference, refx_, stop_requested_,
                                           state_freshness_.hasAccepted(), last_valid_path.hasAccepted());
    if (guard.decision != GuardDecision::PROCEED) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "[pure_pursuit] %s, braking",
                             guard.reason);
        throttle_ctrl_.reset();
        filtered_angle_ = 0.0;
        finall_cmd = encoder_.encodeBrake(racing_num_, guard.brake_force);
        pub_finall_cmd_->publish(finall_cmd);
        dropped_commands_++;
        std_msgs::msg::UInt64 msg;
        msg.data = dropped_commands_;
        dropped_commands_pub_->publish(msg);
        return;
    }
    RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Current path mode: %d", path_mode_);
    const auto& steer = params_.algorithm.steering;
    const auto& throt = params_.algorithm.throttle;

    float delta_max = steer.delta_max;
    int goal_idx = GetGoalIndex();
    const int path_len = static_cast<int>(refx_.size());
    if (goal_idx < 0) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] No valid goal index, hard braking");
        throttle_ctrl_.reset();
        filtered_angle_ = 0.0;
        finall_cmd = encoder_.encodeBrake(racing_num_, actuator_calib_.emergencyBrakeRaw());
        pub_finall_cmd_->publish(finall_cmd);
        return;
    }
    if (goal_idx >= 0 && path_len - goal_idx <= params_.algorithm.path_search.end_decel_points) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] Approaching path end (%d/%d), braking", goal_idx, path_len);
        throttle_ctrl_.reset();
        filtered_angle_ = 0.0;
        finall_cmd = encoder_.encodeBrake(racing_num_, actuator_calib_.softBrakeRaw());
        pub_finall_cmd_->publish(finall_cmd);
        return;
    }
    int kappa_idx = pp_math::clampKappaIdx(goal_idx < 1 ? 1 : goal_idx, path_len);
    double kappa = (path_len >= 3) ? EstimatePathCurvature(kappa_idx) : 0.0;
    double adaptive_lookahead = steer.lookahead_base + steer.lookahead_speed_gain * std::max(0.0, current_speed_) -
                                steer.lookahead_curvature_gain * kappa;
    adaptive_lookahead = std::max(steer.lookahead_min, adaptive_lookahead);
    int lookahead_idx = GetLookaheadIndices(goal_idx, adaptive_lookahead, refx_, refy_);
    if (lookahead_idx >= 0 && lookahead_idx < path_len && lookahead_idx < static_cast<int>(refy_.size())) {
        Eigen::Vector3d product = path_in_base_link_
                                      ? Eigen::Vector3d(refx_[lookahead_idx], refy_[lookahead_idx], 0.0)
                                      : localTf_ * Eigen::Vector3d(refx_[lookahead_idx], refy_[lookahead_idx], 0.0);
        double goalX = product.x();
        double goalY = product.y();
        float alpha = std::atan2(static_cast<float>(goalY), static_cast<float>(goalX));
        alpha = (alpha > kPi) ? (alpha - 2 * kPi) : (alpha < -kPi) ? (alpha + 2 * kPi) : alpha;

        float delta =
            std::atan2(static_cast<float>(steer.pure_pursuit_gain * std::sin(alpha) / adaptive_lookahead), 1.0f);
        delta = std::max(std::min(delta_max, delta), -delta_max);
        if (std::abs(delta - filtered_angle_) > steer.filter_threshold) {
            delta = static_cast<float>(delta * steer.filter_blend_ratio +
                                       filtered_angle_ * (1.0 - steer.filter_blend_ratio));
        }
        filtered_angle_ = delta;
        cmd.steering_angle.data = delta;
        RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Steering angle: %f, steering: %d, speed: %f", delta,
                     steering_, current_speed_);
        steering_ = steering_calib_.encodeRad(cmd.steering_angle.data);
        // #22：纵向油门控制律抽到 pp_core::ThrottleController（P+I + 抗饱和 + 低/高速 blend + 限幅）。
        // #29：显式剖面有效时油门目标取 goal 点速度（与 MPC 同一口径），无效时回退参数表。
        auto throttle_params = throt;
        throttle_params.target_speed = pp_core::SelectThrottleTarget(
            has_explicit_speeds_, std::span<const double>{ref_speeds_.data(), ref_speeds_.size()},
            static_cast<std::size_t>(std::max(goal_idx, 0)), throt.target_speed);
        if (!std::isfinite(throttle_params.target_speed) || throttle_params.target_speed <= 0.0) {
            // 显式目标 0 必须制动，不允许低速固定电流覆盖；无效目标硬制动。
            throttle_ctrl_.reset();
            filtered_angle_ = 0.0;
            const auto brake = std::isfinite(throttle_params.target_speed) && throttle_params.target_speed == 0.0
                                   ? actuator_calib_.softBrakeRaw()
                                   : actuator_calib_.emergencyBrakeRaw();
            finall_cmd = encoder_.encodeBrake(racing_num_, brake);
            pub_finall_cmd_->publish(finall_cmd);
            return;
        }
        pedal_ratio_ = throttle_ctrl_.update(current_speed_, throttle_params);
        cmd.throttle.data = static_cast<float>(static_cast<int>(throttle_ctrl_.lastCurrent()));
        RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Throttle: %f, pedal ratio: %d", cmd.throttle.data,
                     pedal_ratio_);

        // 限幅已在 SteeringCalibration::encodeRad 内完成（min_raw/max_raw）
        finall_cmd = encoder_.encodeDrive(steering_, pedal_ratio_, racing_num_, racing_status_);
        pub_finall_cmd_->publish(finall_cmd);
        dropped_commands_ = 0;
        std_msgs::msg::UInt64 msg;
        msg.data = 0;
        dropped_commands_pub_->publish(msg);
    } else {
        RCLCPP_WARN(node_->get_logger(), "[pure_pursuit] No valid path information");
    }
}

double PurePursuitController::controlRate() const {
    return params_.system.control_rate;
}

double PurePursuitController::startupDelay() const {
    return params_.system.startup_delay;
}

void PurePursuitController::PublishShutdownBrake() {
    common_msgs::msg::HuatVehicleCmd cmd = encoder_.encodeBrake(racing_num_, actuator_calib_.emergencyBrakeRaw());
    pub_finall_cmd_->publish(cmd);
    RCLCPP_WARN(node_->get_logger(), "[pure_pursuit] Shutdown brake published");
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("pure_pursuit_controller");
    PurePursuitController car(node);
    common_msgs::msg::HuatControlCommand cc;
    common_msgs::msg::HuatVehicleCmd a;
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    // ROS1 的 ros::Rate 在 use_sim_time 下跟随仿真时钟。默认的 rclcpp::Rate 走系统时钟，
    // 回放时钟尚未开始时仍会按墙上时间发指令，启动阶段会多出硬刹。
    rclcpp::Rate rate(car.controlRate(), node->get_clock());
    if (car.startupDelay() > 0.0) {
        rclcpp::Rate(1.0 / car.startupDelay(), node->get_clock()).sleep();
    }
    while (rclcpp::ok()) {
        executor.spin_some();
        car.ComputeControlCommand(cc, a);
        car.diag_updater_->force_update();
        rate.sleep();
    }
    car.PublishShutdownBrake();
    rclcpp::Rate(20.0, node->get_clock()).sleep();
    return 0;
}
