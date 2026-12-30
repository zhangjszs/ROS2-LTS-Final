#pragma once

// ROS1 common_msgs/message_freshness.h 的 ROS2 写法。判定条件保持同一套时间戳规则。

#include <cmath>
#include <cstdint>
#include <rclcpp/time.hpp>

namespace common_msgs {

inline double AgeSeconds(const rclcpp::Time& now, const rclcpp::Time& stamp) {
    return static_cast<double>(now.nanoseconds() - stamp.nanoseconds()) / 1000000000.0;
}

class ClockEpoch {
   public:
    bool rewound(const rclcpp::Time& now) {
        const bool backwards = now < last_time_;
        last_time_ = now;
        return backwards;
    }

   private:
    rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
};

template <typename Points>
bool HasFinitePath(const Points& points) {
    if (points.empty()) {
        return false;
    }
    for (const auto& point : points) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            return false;
        }
    }
    return true;
}

enum class FreshnessRejection { NONE, STALE, DUPLICATE, OUT_OF_ORDER, FUTURE, CLOCK_RESET };

inline const char* FreshnessRejectionReason(FreshnessRejection rejection) {
    switch (rejection) {
        case FreshnessRejection::STALE:
            return "source timestamp is stale";
        case FreshnessRejection::DUPLICATE:
            return "source timestamp is not advancing";
        case FreshnessRejection::OUT_OF_ORDER:
            return "source timestamp is out of order";
        case FreshnessRejection::FUTURE:
            return "source timestamp is too far ahead";
        case FreshnessRejection::CLOCK_RESET:
            return "ROS clock moved backwards";
        default:
            return "";
    }
}

class MessageFreshness {
   public:
    MessageFreshness(double timeout = 0.5, double max_future_skew = 0.1)
        : timeout_(timeout), max_future_skew_(max_future_skew) {}

    FreshnessRejection validate(const rclcpp::Time& source_stamp, const rclcpp::Time& arrival_time) const {
        if (has_accepted_ && arrival_time < last_arrival_) {
            return FreshnessRejection::CLOCK_RESET;
        }
        const double age = AgeSeconds(arrival_time, source_stamp);
        if (age < -max_future_skew_) {
            return FreshnessRejection::FUTURE;
        }
        if (age > timeout_) {
            return FreshnessRejection::STALE;
        }
        if (has_accepted_ && source_stamp == last_source_) {
            return FreshnessRejection::DUPLICATE;
        }
        if (has_accepted_ && source_stamp < last_source_) {
            return FreshnessRejection::OUT_OF_ORDER;
        }
        return FreshnessRejection::NONE;
    }

    bool accept(const rclcpp::Time& source_stamp, const rclcpp::Time& arrival_time,
                FreshnessRejection* rejection = nullptr) {
        const FreshnessRejection result = validate(source_stamp, arrival_time);
        if (rejection != nullptr) {
            *rejection = result;
        }
        if (result == FreshnessRejection::CLOCK_RESET) {
            reset();
        }
        if (result != FreshnessRejection::NONE) {
            return false;
        }
        has_accepted_ = true;
        last_source_ = source_stamp;
        last_arrival_ = arrival_time;
        return true;
    }

    bool hasAccepted() const { return has_accepted_; }
    rclcpp::Time lastSource() const { return last_source_; }
    rclcpp::Time lastArrival() const { return last_arrival_; }
    bool isFresh(const rclcpp::Time& now) const {
        if (!has_accepted_ || now < last_arrival_) {
            return false;
        }
        const double source_age = AgeSeconds(now, last_source_);
        return source_age >= -max_future_skew_ && source_age <= timeout_ && AgeSeconds(now, last_arrival_) <= timeout_;
    }

    void reset() {
        has_accepted_ = false;
        last_source_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        last_arrival_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }

   private:
    double timeout_;
    double max_future_skew_;
    bool has_accepted_ = false;
    rclcpp::Time last_source_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_arrival_{0, 0, RCL_ROS_TIME};
};

class PathFreshness {
   public:
    PathFreshness(double timeout = 0.5, double max_future_skew = 0.1)
        : last_message_(timeout, max_future_skew), last_valid_(timeout, max_future_skew) {}

    FreshnessRejection validate(const rclcpp::Time& source_stamp, const rclcpp::Time& arrival_time) const {
        return last_message_.validate(source_stamp, arrival_time);
    }

    bool acceptEmpty(const rclcpp::Time& source_stamp, const rclcpp::Time& arrival_time) {
        const auto rejection = recordMessage(source_stamp, arrival_time);
        return rejection == FreshnessRejection::NONE || rejection == FreshnessRejection::DUPLICATE;
    }

    bool acceptValid(const rclcpp::Time& source_stamp, const rclcpp::Time& arrival_time) {
        if (recordMessage(source_stamp, arrival_time) != FreshnessRejection::NONE) {
            return false;
        }
        last_valid_ = last_message_;
        return true;
    }

    const MessageFreshness& lastValid() const { return last_valid_; }

    void reset() {
        last_message_.reset();
        last_valid_.reset();
    }

   private:
    FreshnessRejection recordMessage(const rclcpp::Time& source_stamp, const rclcpp::Time& arrival_time) {
        FreshnessRejection rejection;
        last_message_.accept(source_stamp, arrival_time, &rejection);
        if (rejection == FreshnessRejection::CLOCK_RESET) {
            last_valid_.reset();
        }
        return rejection;
    }

    MessageFreshness last_message_;
    MessageFreshness last_valid_;
};

}  // namespace common_msgs
