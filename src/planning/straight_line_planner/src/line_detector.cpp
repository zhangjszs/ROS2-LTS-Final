#include "line_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>
#include <ranges>
#include <span>
#include <unordered_set>

// #22：锥桶左右分离谓词收敛到纯 std core（无 ROS context）
#include "cone_boundary.h"

LineDetector::LineDetector(const LineDetectorConfig& cfg) : cfg_(cfg) {}

void LineDetector::ClusterCones(const std::vector<common_msgs::msg::HuatCone>& cones,
                                std::vector<common_msgs::msg::HuatCone>& left,
                                std::vector<common_msgs::msg::HuatCone>& right) {
    left.clear();
    right.clear();
    // 同一跟踪 ID 只保留最近一次观测，再按原左右分离谓词分类。
    std::unordered_set<std::uint32_t> seen;
    std::vector<common_msgs::msg::HuatCone> latest;
    latest.reserve(cones.size());
    for (auto it = cones.rbegin(); it != cones.rend(); ++it) {
        if (!seen.insert(it->id).second)
            continue;
        latest.push_back(*it);
    }
    std::reverse(latest.begin(), latest.end());
    const slp_core::ConeSideSplit split =
        slp_core::SplitConesBySide(std::span<const common_msgs::msg::HuatCone>{latest}, cfg_.center_margin);
    left.reserve(split.left.size());
    right.reserve(split.right.size());
    for (const auto i : split.left) {
        left.push_back(latest[i]);
    }
    for (const auto i : split.right) {
        right.push_back(latest[i]);
    }
}

LineParams LineDetector::HoughFit(const std::vector<common_msgs::msg::HuatCone>& cones) {
    return slp_core::HoughFitCore(std::span<const common_msgs::msg::HuatCone>{cones}, cfg_);
}

bool LineDetector::IsLineGood(const LineParams& line, const std::vector<common_msgs::msg::HuatCone>& cones,
                              double thresh) {
    return slp_core::IsLineGoodCore(line, std::span<const common_msgs::msg::HuatCone>{cones}, thresh, cfg_);
}

LineParams LineDetector::RansacFit(const std::vector<common_msgs::msg::HuatCone>& cones) {
    return slp_core::RansacFitCore(std::span<const common_msgs::msg::HuatCone>{cones}, cfg_);
}

LineParams LineDetector::LeastSquaresFit(const std::vector<common_msgs::msg::HuatCone>& cones) {
    return slp_core::LeastSquaresFitCore(std::span<const common_msgs::msg::HuatCone>{cones}, cfg_);
}

double LineDetector::PointToLineDistance(const geometry_msgs::msg::Point32& p, double m, double b) {
    return slp_core::PointToLineDistanceCore(p, m, b);
}

LineParams LineDetector::ApplyTemporalFilter(const LineParams& current, LineParams& prev, bool& has_prev, int& prev_age,
                                             const char* /*side_name*/, bool* held) {
    return slp_core::ApplyTemporalFilterCore(current, prev, has_prev, prev_age, cfg_, held);
}

void LineDetector::Reset() {
    has_prev_left_ = has_prev_right_ = false;
    prev_left_age_ = prev_right_age_ = 0;
    prev_left_ = {};
    prev_right_ = {};
}

DetectedBoundaries LineDetector::Detect(const std::vector<common_msgs::msg::HuatCone>& cones,
                                        const std::vector<common_msgs::msg::HuatCone>* current_cones) {
    DetectedBoundaries result;
    std::vector<common_msgs::msg::HuatCone> left_cones, right_cones;
    ClusterCones(cones, left_cones, right_cones);

    struct SideFit {
        LineParams line;
        double inlier_threshold = 0.0;
    };
    auto FitSide = [&](const std::vector<common_msgs::msg::HuatCone>& side_cones) -> SideFit {
        if (side_cones.size() < 2) {
            return {};
        }

        if (cfg_.enable_hough) {
            LineParams hough = HoughFit(side_cones);
            if (IsLineGood(hough, side_cones, cfg_.ransac_inlier_threshold))
                return {hough, cfg_.ransac_inlier_threshold};
        }

        LineParams ransac = RansacFit(side_cones);
        if (IsLineGood(ransac, side_cones, cfg_.ransac_inlier_threshold))
            return {ransac, cfg_.ransac_inlier_threshold};

        const double ls_threshold = cfg_.ransac_inlier_threshold * 1.5;
        LineParams ls = LeastSquaresFit(side_cones);
        if (IsLineGood(ls, side_cones, ls_threshold))
            return {ls, ls_threshold};

        return {};
    };

    const SideFit left = FitSide(left_cones);
    const SideFit right = FitSide(right_cones);
    std::vector<common_msgs::msg::HuatCone> current_left, current_right;
    if (current_cones != nullptr)
        ClusterCones(*current_cones, current_left, current_right);
    const auto supports_current = [&](const LineParams& line, const std::vector<common_msgs::msg::HuatCone>& current,
                                      double threshold) {
        // 窗口给出几何，当前帧至少两个内点才能把这一侧算作本帧观测。
        constexpr int kMinCurrentInliers = 2;
        if (current_cones == nullptr)
            return true;
        if (!line.valid)
            return false;
        return std::count_if(current.begin(), current.end(), [&](const auto& cone) {
                   return PointToLineDistance(cone.position_base_link, line.slope, line.intercept) < threshold;
               }) >= kMinCurrentInliers;
    };
    const LineParams raw_left = supports_current(left.line, current_left, left.inlier_threshold) ? left.line : LineParams();
    const LineParams raw_right =
        supports_current(right.line, current_right, right.inlier_threshold) ? right.line : LineParams();

    result.left = ApplyTemporalFilter(raw_left, prev_left_, has_prev_left_, prev_left_age_, "Left", &result.left_held);
    result.right =
        ApplyTemporalFilter(raw_right, prev_right_, has_prev_right_, prev_right_age_, "Right", &result.right_held);
    result.left_observed = raw_left.valid && !result.left_held &&
                           IsLineGood(result.left, left_cones, left.inlier_threshold) &&
                           supports_current(result.left, current_left, left.inlier_threshold);
    result.right_observed = raw_right.valid && !result.right_held &&
                            IsLineGood(result.right, right_cones, right.inlier_threshold) &&
                            supports_current(result.right, current_right, right.inlier_threshold);
    result.success = result.left.valid && result.right.valid;

    return result;
}
