#include <gtest/gtest.h>
#include <planning/longitudinal_planning.hpp>

static LongitudinalPlanner booth() {
    LongitudinalPlanner::Config c;
    c.speed_limit = 12.0;
    return LongitudinalPlanner(c);
}

TEST(LongitudinalIdm, StandstillGapIs12m) {
    EXPECT_DOUBLE_EQ(LongitudinalPlanner::Config{}.s0, 12.0);
}

// cipo_v is the lead's absolute speed. Closing on a stopped car brakes harder
// than following a car at the same speed and the same gap.
TEST(LongitudinalIdm, ClosingOnStoppedCarBrakesHarderThanFollowing) {
    auto idm = booth();
    const double closing = idm.compute_acceleration(0.0, 12.0, true, 0.0, 40.0);
    const double following = idm.compute_acceleration(0.0, 12.0, true, 12.0, 40.0);
    EXPECT_LT(closing, following);
    EXPECT_LT(closing, -3.0);  // about -3.8 m/s2 with s0 12 m
}
