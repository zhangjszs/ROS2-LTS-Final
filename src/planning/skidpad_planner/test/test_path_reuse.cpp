#include <gtest/gtest.h>

#include "path_reuse.hpp"

namespace {

path_reuse::TimedPath StraightPath() {
    path_reuse::TimedPath path;
    path.points_global = {{10.0, 20.0}, {11.0, 20.0}};
    return path;
}

constexpr std::int64_t kSec = 1000000000LL;

}  // namespace

TEST(BoundedPathReuse, ExpiresFromObservationDespiteDegradedCallbacks) {
    path_reuse::BoundedPathReuse reuse(0.5);
    ASSERT_TRUE(reuse.Store(StraightPath(), 100 * kSec, 100 * kSec));
    for (int frame = 1; frame <= 9; ++frame) {
        EXPECT_TRUE(reuse.CanReuse(100 * kSec + frame * 50000000LL));
    }
    EXPECT_FALSE(reuse.CanReuse(100 * kSec + 510000000LL));
}

TEST(BoundedPathReuse, RepeatedOldObservationDoesNotRenewDeadline) {
    path_reuse::BoundedPathReuse reuse(0.5);
    ASSERT_TRUE(reuse.Store(StraightPath(), 100 * kSec, 100 * kSec));
    ASSERT_TRUE(reuse.CanReuse(100 * kSec));
    EXPECT_FALSE(reuse.Store(StraightPath(), 100 * kSec, 100 * kSec + 50000000LL));
    EXPECT_FALSE(reuse.Store(StraightPath(), 70 * kSec, 100 * kSec + 50000000LL));
}

TEST(BoundedPathReuse, ReprojectsGlobalPathUsingLatestPose) {
    path_reuse::BoundedPathReuse reuse(0.5);
    ASSERT_TRUE(reuse.Store(StraightPath(), 100 * kSec, 100 * kSec));
    const auto points = reuse.PointsInBaseLink(9.0, 21.0, 1.5707963267948966);
    ASSERT_EQ(points.size(), 2u);
    EXPECT_NEAR(points[0].x, -1.0, 1e-9);
    EXPECT_NEAR(points[0].y, -1.0, 1e-9);
}

TEST(CurrentObservation, ZeroStampOrExactMapStampIsCurrent) {
    EXPECT_TRUE(path_reuse::IsCurrentObservation(0, 123));
    EXPECT_TRUE(path_reuse::IsCurrentObservation(123, 123));
    EXPECT_FALSE(path_reuse::IsCurrentObservation(122, 123));
}

TEST(MessageFreshness, RejectsDuplicateAndStaleSourceStamp) {
    path_reuse::MessageFreshness freshness(0.3, 0.1);
    EXPECT_TRUE(freshness.accept(100 * kSec, 100 * kSec));
    EXPECT_FALSE(freshness.accept(100 * kSec, 100 * kSec + 10000000LL));
    EXPECT_TRUE(freshness.isFresh(100 * kSec + 200000000LL));
    EXPECT_FALSE(freshness.isFresh(100 * kSec + 400000000LL));
}
