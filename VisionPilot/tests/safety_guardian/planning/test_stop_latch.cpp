#include <gtest/gtest.h>
#include <planning/planning.hpp>

TEST(StopLatch, HoldsBrakeAfterCipoLost) {
    Planner p(12.0, 1.4);
    p.compute_plan(0.0, 0.0, 0.0, 0.5, true, 0.0, 10.0);
    EXPECT_LE(p.compute_plan(0.0, 0.0, 0.0, 0.5, false, 12.0, 9999.0).acceleration, -1.0);
}

TEST(StopLatch, ReleasesWhenCipoMovesAway) {
    Planner p(12.0, 1.4);
    p.compute_plan(0.0, 0.0, 0.0, 0.5, true, 0.0, 10.0);
    EXPECT_GT(p.compute_plan(0.0, 0.0, 0.0, 0.5, true, 2.0, 20.0).acceleration, -1.0);
}

TEST(StopLatch, ArmsAtTheStandstillGapPlus3m) {
    Planner p(12.0, 1.4, 2.0);
    p.compute_plan(0.0, 0.0, 0.0, 0.5, true, 0.0, 10.0);  // 10 m is beyond 2 m + 3 m
    EXPECT_GT(p.compute_plan(0.0, 0.0, 0.0, 0.5, false, 12.0, 9999.0).acceleration, -1.0);
}
