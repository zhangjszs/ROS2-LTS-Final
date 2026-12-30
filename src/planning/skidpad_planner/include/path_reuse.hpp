#pragma once

// 与 ROS1 common_msgs/path_reuse.h、message_freshness.h 对齐的纯 std 实现。
// 时间一律用纳秒，便于脱离 ROS 做单测。

#include <cmath>
#include <cstdint>
#include <vector>

namespace path_reuse {

inline bool IsCurrentObservation(std::int64_t cone_stamp_ns, std::int64_t map_stamp_ns) {
    return cone_stamp_ns == 0 || cone_stamp_ns == map_stamp_ns;
}

inline double AgeSeconds(std::int64_t now_ns, std::int64_t stamp_ns) {
    return static_cast<double>(now_ns - stamp_ns) / 1e9;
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

    bool Store(const TimedPath& path, std::int64_t observation_stamp_ns, std::int64_t arrival_stamp_ns) {
        if (path.points_global.empty() || !std::isfinite(path.x) || !std::isfinite(path.y) ||
            !std::isfinite(path.theta)) {
            return false;
        }
        for (const Point2D& point : path.points_global) {
            if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
                return false;
            }
        }
        const double age = AgeSeconds(arrival_stamp_ns, observation_stamp_ns);
        if (age > max_age_ || age < -max_future_skew_) {
            return false;
        }
        if (has_path_ && observation_stamp_ns <= observation_stamp_ns_) {
            return false;
        }
        path_ = path;
        observation_stamp_ns_ = observation_stamp_ns;
        arrival_stamp_ns_ = arrival_stamp_ns;
        has_path_ = true;
        return true;
    }

    bool CanReuse(std::int64_t now_ns) const {
        if (!has_path_ || now_ns == 0 || now_ns < arrival_stamp_ns_) {
            return false;
        }
        const double age = AgeSeconds(now_ns, observation_stamp_ns_);
        return age <= max_age_ && age >= -max_future_skew_ && AgeSeconds(now_ns, arrival_stamp_ns_) <= max_age_;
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

    std::int64_t observation_stamp_ns() const { return observation_stamp_ns_; }

    void Reset() {
        has_path_ = false;
        path_.points_global.clear();
    }

   private:
    double max_age_;
    double max_future_skew_;
    TimedPath path_;
    std::int64_t observation_stamp_ns_ = 0;
    std::int64_t arrival_stamp_ns_ = 0;
    bool has_path_ = false;
};

class MessageFreshness {
   public:
    MessageFreshness(double timeout = 0.5, double max_future_skew = 0.1)
        : timeout_(timeout), max_future_skew_(max_future_skew) {}

    bool accept(std::int64_t source_stamp_ns, std::int64_t arrival_ns) {
        if (has_accepted_ && arrival_ns < last_arrival_ns_) {
            reset();
        }
        const double age = AgeSeconds(arrival_ns, source_stamp_ns);
        if (age < -max_future_skew_ || age > timeout_) {
            return false;
        }
        if (has_accepted_ && source_stamp_ns <= last_source_ns_) {
            return false;
        }
        has_accepted_ = true;
        last_source_ns_ = source_stamp_ns;
        last_arrival_ns_ = arrival_ns;
        return true;
    }

    bool hasAccepted() const { return has_accepted_; }
    std::int64_t lastSourceNs() const { return last_source_ns_; }

    bool isFresh(std::int64_t now_ns) const {
        if (!has_accepted_ || now_ns < last_arrival_ns_) {
            return false;
        }
        const double source_age = AgeSeconds(now_ns, last_source_ns_);
        return source_age >= -max_future_skew_ && source_age <= timeout_ &&
               AgeSeconds(now_ns, last_arrival_ns_) <= timeout_;
    }

    void reset() {
        has_accepted_ = false;
        last_source_ns_ = 0;
        last_arrival_ns_ = 0;
    }

   private:
    double timeout_;
    double max_future_skew_;
    bool has_accepted_ = false;
    std::int64_t last_source_ns_ = 0;
    std::int64_t last_arrival_ns_ = 0;
};

class ClockEpoch {
   public:
    bool rewound(std::int64_t now_ns) {
        const bool backwards = now_ns < last_time_ns_;
        last_time_ns_ = now_ns;
        return backwards;
    }

   private:
    std::int64_t last_time_ns_ = 0;
};

}  // namespace path_reuse
