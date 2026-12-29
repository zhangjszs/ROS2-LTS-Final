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
                   actuator_calib_.softBrakeRaw()) {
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

void PurePursuitController::OnPathLimitsMessage(const common_msgs::msg::HuatPathLimits::ConstSharedPtr& msgs) {
    if (not this->localTfValid_) {
        RCLCPP_WARN(node_->get_logger(), "[pure_pursuit] Vehicle state not received");
        return;
    }
    const rclcpp::Time now = node_->now();
    const rclcpp::Time stamp(msgs->header.stamp);
    double stamp_age = (now - stamp).seconds();
    const bool stamp_usable = stamp.nanoseconds() != 0 && stamp_age <= params_.safety.path_timeout && stamp_age >= -0.1;
    const bool duplicate_reuse = has_path_stamp_ && stamp == last_path_stamp_ && !msgs->replan &&
                                 pp_math::isBaseLinkFrame(msgs->header.frame_id) && !refx_.empty();
    const bool stamp_advances = !has_path_stamp_ || stamp > last_path_stamp_;
    if (!stamp_usable || (!stamp_advances && !duplicate_reuse)) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] Rejecting path stamp age=%.3f replan=%d", stamp_age, msgs->replan ? 1 : 0);
        return;
    }
    if (msgs->path.empty()) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] Received empty path, clearing reference");
        refx_.clear();
        refy_.clear();
        ref_speeds_.clear();
        has_explicit_speeds_ = false;
        last_goal_idx_ = -1;
        last_path_stamp_ = stamp;
        has_path_stamp_ = true;
        return;
    }
    bool geometry_ok = msgs->path.size() >= 2 && common_msgs::contract::isFrameSupported(msgs->header.frame_id);
    if (geometry_ok) {
        for (const auto& point : msgs->path) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
                geometry_ok = false;
                break;
            }
        }
    }
    if (!geometry_ok) {
        RCLCPP_WARN(node_->get_logger(), "[pure_pursuit] Invalid path rejected; clearing active reference");
        refx_.clear();
        refy_.clear();
        ref_speeds_.clear();
        has_received_path_ = false;
        has_explicit_speeds_ = false;
        last_goal_idx_ = -1;
        return;
    }
    path_in_base_link_ = pp_math::isBaseLinkFrame(msgs->header.frame_id);
    has_received_path_ = true;
    if (!duplicate_reuse) {
        last_path_stamp_ = stamp;
        has_path_stamp_ = true;
    }
    refx_.clear();
    refy_.clear();
    ref_speeds_.clear();
    refx_.reserve(msgs->path.size());
    refy_.reserve(msgs->path.size());
    ref_speeds_.reserve(msgs->target_speeds.size());
    last_goal_idx_ = -1;
    for (const auto& pt : msgs->path) {
        refx_.push_back(pt.x);
        refy_.push_back(pt.y);
    }
    // #29：速度权威收敛——显式剖面有效时油门目标走 profiler，参数表仅作降级回退。
    has_explicit_speeds_ =
        common_msgs::contract::targetSpeedsEffective(std::span<const double>{msgs->target_speeds}, msgs->path.size());
    for (double s : msgs->target_speeds) {
        ref_speeds_.push_back(s);
    }
    path_mode_++;
    RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Received path with %zu points", msgs->path.size());

    last_path_time_ = now;
    stamp_age = (now - msgs->header.stamp).seconds();
    // issue #12：回放识别由显式参数控制；<0 为严格模式（取消 10s 猜测，一律按真实延迟判定）
    const double replay_gap = params_.safety.path_replay_stamp_gap_sec;
    if (replay_gap >= 0.0 && stamp_age > replay_gap) {
        if (last_path_time_prev_.nanoseconds() / 1e9 > 0) {
            last_latency_ = (now - last_path_time_prev_).seconds();
        }
        last_path_time_prev_ = now;
        RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Pipeline interval: %.1f ms (rosbag mode)",
                     last_latency_ * 1000);
    } else {
        last_latency_ = stamp_age;
        last_path_time_prev_ = now;
        if (last_latency_ > 0.1) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "[pure_pursuit] High latency: %.0f ms (threshold: 100 ms)", last_latency_ * 1000);
        } else {
            RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Latency: %.1f ms", last_latency_ * 1000);
        }
    }

    std_msgs::msg::Float64MultiArray arr;
    arr.data = {last_latency_ * 1000.0};
    latency_pub_->publish(arr);
}

void PurePursuitController::OnCarStateMessage(const common_msgs::msg::HuatCarstate::ConstSharedPtr& msgs) {
    // issue #12：在接收活性（last_state_time_）之外叠加来源年龄验证；超龄/异常未来时间不刷新看门狗，
    // 由既有 input_guard 超时路径触发 braking。默认 -1 禁用（设备时钟未标定前不臆判）
    const double age_tol = params_.safety.state_source_age_tolerance_sec;
    if (age_tol >= 0.0) {
        const double source_age = (node_->now() - msgs->header.stamp).seconds();
        if (source_age > age_tol || source_age < -age_tol) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "[pure_pursuit] Stale/invalid vehicle_state (source age %.3fs, tol %.3fs), ignored",
                                 source_age, age_tol);
            return;
        }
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
    this->localTfValid_ = true;

    const rclcpp::Time state_stamp(msgs->header.stamp);
    const double state_age = (node_->now() - state_stamp).seconds();
    if (state_stamp.nanoseconds() == 0 || state_age > params_.safety.state_timeout || state_age < -0.1 ||
        (has_state_stamp_ && state_stamp <= last_state_stamp_)) {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "[pure_pursuit] Rejecting vehicle state stamp age=%.3f", state_age);
        return;
    }
    current_x_ = msgs->car_state.x;
    current_y_ = msgs->car_state.y;
    current_speed_ = msgs->v;
    last_state_time_ = node_->now();
    last_state_stamp_ = state_stamp;
    has_state_stamp_ = true;
    has_received_state_ = true;
    RCLCPP_DEBUG(node_->get_logger(), "[pure_pursuit] Current position: x=%f y=%f", current_x_, current_y_);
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
    rclcpp::Time now = node_->now();
    GuardResult guard = input_guard_.check(now, last_state_time_, last_path_time_, refx_, stop_requested_,
                                           has_received_state_, has_received_path_);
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
    rclcpp::Rate rate(car.controlRate());
    if (car.startupDelay() > 0.0) {
        rclcpp::Rate(1.0 / car.startupDelay()).sleep();
    }
    while (rclcpp::ok()) {
        executor.spin_some();
        car.ComputeControlCommand(cc, a);
        car.diag_updater_->force_update();
        rate.sleep();
    }
    car.PublishShutdownBrake();
    rclcpp::Rate(20.0).sleep();
    return 0;
}
