#include <algorithm>
#include <cmath>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <stop_token>
#include <thread>

#include "common_msgs/msg/huat_carstate.hpp"
#include "common_msgs/msg/huat_path_limits.hpp"
#include "common_msgs/msg/huat_stop.hpp"
#include "interface_contract_qos.hpp"
#include "message_freshness.hpp"
#include "safety_monitor/stop_state_machine.h"

class SafetyMonitor {
   public:
    SafetyMonitor() : node_(rclcpp::Node::make_shared("safety_monitor")) {
        const double planner_timeout = node_->declare_parameter("planner_timeout", 0.5);
        const double state_timeout = node_->declare_parameter("state_timeout", 0.3);
        const double max_future_skew = node_->declare_parameter("max_future_skew", 0.1);
        planner_timeout_ = planner_timeout;
        path_freshness_ = common_msgs::PathFreshness(planner_timeout, max_future_skew);
        state_freshness_ = common_msgs::MessageFreshness(state_timeout, max_future_skew);

        const auto path_topic = node_->declare_parameter<std::string>("pathlimits_topic", "/planning/pathlimits");
        const auto state_topic =
            node_->declare_parameter<std::string>("vehicle_state_topic", "/localization/vehicle_state");
        const auto stop_topic = node_->declare_parameter<std::string>("stop_topic", "/system/stop");
        const auto request_topic = node_->declare_parameter<std::string>("stop_request_topic", "");
        const auto reset_topic = node_->declare_parameter<std::string>("reset_stop_topic", "");

        // 队列深度对齐 ROS1：路径和状态各 10。停车话题保持锁存，对应 ROS1 的 latched publisher。
        sub_pathlimits_ = node_->create_subscription<common_msgs::msg::HuatPathLimits>(
            path_topic, 10, [this](const common_msgs::msg::HuatPathLimits::ConstSharedPtr msg) { OnPathLimits(msg); });
        sub_vehicle_state_ = node_->create_subscription<common_msgs::msg::HuatCarstate>(
            state_topic, 10, [this](const common_msgs::msg::HuatCarstate::ConstSharedPtr msg) { OnVehicleState(msg); });
        if (!request_topic.empty()) {
            sub_stop_request_ = node_->create_subscription<common_msgs::msg::HuatStop>(
                request_topic, 10,
                [this](const common_msgs::msg::HuatStop::ConstSharedPtr msg) { OnStopRequest(msg); });
        }
        if (!reset_topic.empty()) {
            sub_reset_ = node_->create_subscription<common_msgs::msg::HuatStop>(
                reset_topic, 1, [this](const common_msgs::msg::HuatStop::ConstSharedPtr msg) { OnResetStop(msg); });
        }
        pub_stop_ = node_->create_publisher<common_msgs::msg::HuatStop>(
            stop_topic, common_msgs::contract::makeQoS(common_msgs::contract::kQosStop));

        diag_updater_ = std::make_shared<diagnostic_updater::Updater>(node_);
        diag_updater_->add("Safety Monitor Health", this, &SafetyMonitor::DiagnoseHealth);
        diag_updater_->setHardwareID("safety_monitor");
        RCLCPP_INFO(node_->get_logger(),
                    "[safety_monitor] Started (timeout=%.1fs, pathlimits=%s, stop=%s, stop_request=%s)",
                    planner_timeout, path_topic.c_str(), stop_topic.c_str(),
                    request_topic.empty() ? "<disabled>" : request_topic.c_str());
        RCLCPP_INFO(node_->get_logger(),
                    "[safety_monitor] Timeout starts after first vehicle_state; empty pathlimits are not heartbeats");
    }

    ~SafetyMonitor() { stopWatchdog(); }
    void startWatchdog() {
        if (!watchdog_thread_.joinable()) {
            watchdog_thread_ = std::jthread([this](std::stop_token st) { watchdogLoop(st); });
        }
    }
    void stopWatchdog() {
        if (watchdog_thread_.joinable()) {
            watchdog_thread_.request_stop();
            watchdog_thread_.join();
        }
    }
    void spin() {
        startWatchdog();
        rclcpp::spin(node_);
        stopWatchdog();
    }

   private:
    void watchdogLoop(std::stop_token st) {
        // 与 ROS1 的 ros::Rate 一样，检查周期跟随 ROS 时钟。
        rclcpp::Rate rate(50.0, node_->get_clock());
        while (!st.stop_requested() && rclcpp::ok()) {
            {
                std::scoped_lock lock(state_mutex_);
                checkPlannerLiveness();
            }
            diag_updater_->force_update();
            rate.sleep();
        }
    }

    void DiagnoseHealth(diagnostic_updater::DiagnosticStatusWrapper& stat) {
        std::scoped_lock lock(state_mutex_);
        const StopState state = state_machine_.state();
        if (state == StopState::TIMEOUT_STOP) {
            stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "Input timeout stop active");
        } else if (state == StopState::REQUEST_STOP) {
            stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Stop request active (race finished)");
        } else if (!state_freshness_.hasAccepted()) {
            stat.summary(diagnostic_msgs::msg::DiagnosticStatus::STALE, "No vehicle state received yet");
        } else if (!path_available_) {
            stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Waiting for a valid path");
        } else {
            stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "Running");
        }
        stat.add("Stop active", stop_active_);
        stat.add("Current speed", current_speed_);
        if (state_freshness_.hasAccepted()) {
            stat.add("Planner timeout remaining (s)",
                     std::max(0.0, planner_timeout_ - common_msgs::AgeSeconds(node_->now(), pathDeadlineReference())));
        }
        stat.add("Has vehicle state", state_freshness_.hasAccepted());
    }

    void OnPathLimits(const common_msgs::msg::HuatPathLimits::ConstSharedPtr& msg) {
        std::scoped_lock lock(state_mutex_);
        const rclcpp::Time now = node_->now();
        checkClock(now);
        if (now.nanoseconds() == 0) {
            return;
        }
        const rclcpp::Time stamp(msg->header.stamp);
        if (msg->path.empty()) {
            if (path_freshness_.acceptEmpty(stamp, now)) {
                path_available_ = false;
            }
            return;
        }
        const auto rejection = path_freshness_.validate(stamp, now);
        if (rejection != common_msgs::FreshnessRejection::NONE) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "[safety_monitor] Rejecting pathlimits: %s (stamp=%.3f now=%.3f)",
                                 common_msgs::FreshnessRejectionReason(rejection), stamp.seconds(), now.seconds());
            return;
        }
        if (!common_msgs::HasFinitePath(msg->path)) {
            return;
        }
        path_freshness_.acceptValid(stamp, now);
        path_available_ = true;
        clearTimeoutIfReady(now);
    }

    void OnVehicleState(const common_msgs::msg::HuatCarstate::ConstSharedPtr& msg) {
        std::scoped_lock lock(state_mutex_);
        const rclcpp::Time now = node_->now();
        checkClock(now);
        if (now.nanoseconds() == 0 || !std::isfinite(msg->v) || !std::isfinite(msg->car_state.x) ||
            !std::isfinite(msg->car_state.y) || !std::isfinite(msg->car_state.theta)) {
            return;
        }
        const bool first_state = !state_freshness_.hasAccepted();
        common_msgs::FreshnessRejection rejection;
        const rclcpp::Time stamp(msg->header.stamp);
        if (!state_freshness_.accept(stamp, now, &rejection)) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                 "[safety_monitor] Rejecting vehicle state: %s (stamp=%.3f now=%.3f)",
                                 common_msgs::FreshnessRejectionReason(rejection), stamp.seconds(), now.seconds());
            return;
        }
        if (first_state) {
            first_state_arrival_ = now;
        }
        current_speed_ = msg->v;
        clearTimeoutIfReady(now);
    }

    void clearTimeoutIfReady(const rclcpp::Time& now) {
        if (path_available_ && path_freshness_.lastValid().isFresh(now) && state_freshness_.isFresh(now)) {
            const auto result = state_machine_.onPathReceived();
            if (result.action == StopAction::CLEAR_STOP) {
                RCLCPP_INFO(node_->get_logger(),
                            "[safety_monitor] Fresh state and path available, clearing timeout stop");
                publishStop(false);
            }
        }
    }

    void OnStopRequest(const common_msgs::msg::HuatStop::ConstSharedPtr& msg) {
        std::scoped_lock lock(state_mutex_);
        if (msg->stop) {
            const auto result = state_machine_.onStopRequested();
            if (result.action == StopAction::PUBLISH_STOP) {
                RCLCPP_WARN(node_->get_logger(),
                            "[safety_monitor] Stop request received (race finished), publishing stop");
                publishStop(true);
            }
        }
    }

    void OnResetStop(const common_msgs::msg::HuatStop::ConstSharedPtr& msg) {
        std::scoped_lock lock(state_mutex_);
        if (!msg->stop) {
            const auto result = state_machine_.onManualReset();
            if (result.action == StopAction::CLEAR_STOP) {
                RCLCPP_WARN(node_->get_logger(),
                            "[safety_monitor] Manual reset received, clearing REQUEST_STOP, returning to IDLE");
                publishStop(false);
            }
        }
    }

    void checkPlannerLiveness() {
        const rclcpp::Time now = node_->now();
        checkClock(now);
        if (!state_freshness_.hasAccepted()) {
            return;
        }
        const bool state_timed_out = !state_freshness_.isFresh(now);
        const bool path_timed_out = common_msgs::AgeSeconds(now, pathDeadlineReference()) > planner_timeout_;
        if ((state_timed_out || path_timed_out) &&
            state_machine_.onTimeoutExpired().action == StopAction::PUBLISH_STOP) {
            RCLCPP_WARN(node_->get_logger(), "[safety_monitor] %s timeout, publishing stop",
                        state_timed_out ? "Vehicle state" : "Planner");
            publishStop(true);
        }
    }

    void publishStop(bool stop) {
        common_msgs::msg::HuatStop msg;
        msg.header.stamp = node_->now();
        msg.header.frame_id = "map";
        msg.stop = stop;
        pub_stop_->publish(msg);
        stop_active_ = stop;
    }

    void checkClock(const rclcpp::Time& now) {
        if (!clock_.rewound(now)) {
            return;
        }
        RCLCPP_WARN(node_->get_logger(), "[safety_monitor] ROS clock moved backwards; requiring fresh state and path");
        path_available_ = false;
        path_freshness_.reset();
        state_freshness_.reset();
        if (state_machine_.onTimeoutExpired().action == StopAction::PUBLISH_STOP) {
            publishStop(true);
        }
    }

    rclcpp::Time pathDeadlineReference() const {
        const auto& last_valid_path = path_freshness_.lastValid();
        if (!last_valid_path.hasAccepted()) {
            return first_state_arrival_;
        }
        return std::min(last_valid_path.lastSource(), last_valid_path.lastArrival());
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<common_msgs::msg::HuatPathLimits>::SharedPtr sub_pathlimits_;
    rclcpp::Subscription<common_msgs::msg::HuatCarstate>::SharedPtr sub_vehicle_state_;
    rclcpp::Subscription<common_msgs::msg::HuatStop>::SharedPtr sub_stop_request_;
    rclcpp::Subscription<common_msgs::msg::HuatStop>::SharedPtr sub_reset_;
    rclcpp::Publisher<common_msgs::msg::HuatStop>::SharedPtr pub_stop_;

    rclcpp::Time first_state_arrival_{0, 0, RCL_ROS_TIME};
    common_msgs::ClockEpoch clock_;
    double planner_timeout_ = 0.5;
    common_msgs::PathFreshness path_freshness_;
    common_msgs::MessageFreshness state_freshness_;
    bool path_available_ = false;
    StopStateMachine state_machine_;
    double current_speed_ = 0.0;
    bool stop_active_ = false;
    mutable std::mutex state_mutex_;
    std::jthread watchdog_thread_;
    std::shared_ptr<diagnostic_updater::Updater> diag_updater_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    SafetyMonitor monitor;
    monitor.spin();
    return 0;
}
