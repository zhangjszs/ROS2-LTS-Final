#pragma once

// ROS1 common_msgs/path_reuse.h 的 ROS2 写法。

#include <cmath>
#include <rclcpp/time.hpp>
#include <vector>

#include "message_freshness.hpp"

namespace path_reuse {

inline bool IsCurrentObservation(const rclcpp::Time& cone_stamp, const rclcpp::Time& map_stamp) {
    return cone_stamp.nanoseconds() == 0 || cone_stamp == map_stamp;
}

struct Point2D {
    double x = 0.0;
    double y = 0.0;
    Point2D() = default;
    Point2D(double x_value, double y_value) : x(x_value), y(y_value) {}
};

struct TimedPath {
    std::vector<Point2D> points_global;
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
};

class BoundedPathReuse {
   public:
    BoundedPathReuse(double max_age, double max_future_skew = 0.1)
        : max_age_(max_age), max_future_skew_(max_future_skew) {}

    bool Store(const TimedPath& path, const rclcpp::Time& observation_stamp, const rclcpp::Time& arrival_stamp) {
        if (path.points_global.empty() || !std::isfinite(path.x) || !std::isfinite(path.y) ||
            !std::isfinite(path.theta)) {
            return false;
        }
        for (const Point2D& point : path.points_global) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
                return false;
            }
        }
        const double age = common_msgs::AgeSeconds(arrival_stamp, observation_stamp);
        if (age > max_age_ || age < -max_future_skew_) {
            return false;
        }
        if (has_path_ && observation_stamp <= observation_stamp_) {
            return false;
        }
        path_ = path;
        observation_stamp_ = observation_stamp;
        arrival_stamp_ = arrival_stamp;
        has_path_ = true;
        return true;
    }

    bool CanReuse(const rclcpp::Time& now) const {
        if (!has_path_ || now.nanoseconds() == 0 || now < arrival_stamp_) {
            return false;
        }
        const double age = common_msgs::AgeSeconds(now, observation_stamp_);
        return age <= max_age_ && age >= -max_future_skew_ && common_msgs::AgeSeconds(now, arrival_stamp_) <= max_age_;
    }

    std::vector<Point2D> PointsInBaseLink(double x, double y, double theta) const {
        std::vector<Point2D> points;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(theta)) {
            return points;
        }
        const double cos_theta = std::cos(theta);
        const double sin_theta = std::sin(theta);
        points.reserve(path_.points_global.size());
        for (const Point2D& point : path_.points_global) {
            const double dx = point.x - x;
            const double dy = point.y - y;
            points.emplace_back(cos_theta * dx + sin_theta * dy, -sin_theta * dx + cos_theta * dy);
        }
        return points;
    }

    rclcpp::Time observation_stamp() const { return observation_stamp_; }
    void Reset() {
        has_path_ = false;
        path_.points_global.clear();
    }

   private:
    double max_age_;
    double max_future_skew_;
    TimedPath path_;
    rclcpp::Time observation_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time arrival_stamp_{0, 0, RCL_ROS_TIME};
    bool has_path_ = false;
};

}  // namespace path_reuse
