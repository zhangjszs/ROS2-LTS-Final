#include <gtest/gtest.h>

#include <rclcpp/time.hpp>

#include "path_reuse.hpp"

namespace {

path_reuse::TimedPath StraightPath() {
    path_reuse::TimedPath path;
    path.points_global = {{10.0, 20.0}, {11.0, 20.0}};
    return path;
}

rclcpp::Time Stamp(double seconds) {
    return rclcpp::Time(static_cast<int64_t>(seconds * 1e9), RCL_ROS_TIME);
}

}  // namespace

TEST(BoundedPathReuse, ExpiresFromObservationDespiteDegradedCallbacks) {
    path_reuse::BoundedPathReuse reuse(0.5);
    ASSERT_TRUE(reuse.Store(StraightPath(), Stamp(100.0), Stamp(100.0)));
    for (int frame = 1; frame <= 9; ++frame) {
        EXPECT_TRUE(reuse.CanReuse(Stamp(100.0 + 0.05 * frame)));
    }
    EXPECT_FALSE(reuse.CanReuse(Stamp(100.51)));
}

TEST(BoundedPathReuse, RepeatedOldObservationDoesNotRenewDeadline) {
    path_reuse::BoundedPathReuse reuse(0.5);
    ASSERT_TRUE(reuse.Store(StraightPath(), Stamp(100.0), Stamp(100.0)));
    ASSERT_TRUE(reuse.CanReuse(Stamp(100.0)));
    EXPECT_FALSE(reuse.Store(StraightPath(), Stamp(100.0), Stamp(100.05)));
    EXPECT_FALSE(reuse.Store(StraightPath(), Stamp(70.0), Stamp(100.05)));
    path_reuse::BoundedPathReuse already_stale(0.5);
    EXPECT_FALSE(already_stale.Store(StraightPath(), Stamp(70.0), Stamp(100.0)));
}

TEST(BoundedPathReuse, ReprojectsGlobalPathUsingLatestPose) {
    path_reuse::BoundedPathReuse reuse(0.5);
    ASSERT_TRUE(reuse.Store(StraightPath(), Stamp(100.0), Stamp(100.0)));
    const auto points = reuse.PointsInBaseLink(9.0, 21.0, 1.5707963267948966);
    ASSERT_EQ(points.size(), 2u);
    EXPECT_NEAR(points[0].x, -1.0, 1e-9);
    EXPECT_NEAR(points[0].y, -1.0, 1e-9);
}

TEST(BoundedPathReuse, RejectsClockRegressionAndExcessiveFutureTime) {
    path_reuse::BoundedPathReuse reuse(0.5, 0.1);
    ASSERT_TRUE(reuse.Store(StraightPath(), Stamp(100.0), Stamp(100.0)));
    EXPECT_FALSE(reuse.CanReuse(Stamp(99.0)));
    EXPECT_FALSE(reuse.Store(StraightPath(), Stamp(101.0), Stamp(100.0)));
}

TEST(BoundedPathReuse, FreshObservationRestoresReuse) {
    path_reuse::BoundedPathReuse reuse(0.5);
    ASSERT_TRUE(reuse.Store(StraightPath(), Stamp(100.0), Stamp(100.0)));
    EXPECT_FALSE(reuse.CanReuse(Stamp(105.0)));
    ASSERT_TRUE(reuse.Store(StraightPath(), Stamp(105.0), Stamp(105.0)));
    EXPECT_TRUE(reuse.CanReuse(Stamp(105.0)));
    EXPECT_EQ(reuse.observation_stamp(), Stamp(105.0));
}
