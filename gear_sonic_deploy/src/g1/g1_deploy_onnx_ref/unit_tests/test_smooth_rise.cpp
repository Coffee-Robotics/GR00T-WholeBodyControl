#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "../include/smooth_rise.hpp"

namespace {

TEST(SmoothRise, StartsWhereTheJointsWereAndEndsAtTheDefaultPose) {
  SmoothRise<3> rise;
  EXPECT_FALSE(rise.Begun());
  rise.Begin({0.5, -0.2, 1.0});
  EXPECT_TRUE(rise.Begun());
  EXPECT_DOUBLE_EQ(rise.Target(0, 0.0, 0.0, 3.0), 0.5);
  EXPECT_DOUBLE_EQ(rise.Target(1, 0.3, 0.0, 3.0), -0.2);
  EXPECT_DOUBLE_EQ(rise.Target(0, 0.0, 3.0, 3.0), 0.0);
  EXPECT_DOUBLE_EQ(rise.Target(2, -1.0, 3.0, 3.0), -1.0);
  EXPECT_DOUBLE_EQ(rise.Target(2, -1.0, 10.0, 3.0), -1.0);    // and stays there past the end
}

TEST(SmoothRise, CoversTheWayEvenlyAndNotMostOfItAtOnce) {
  // Halfway through the rise, halfway along the path; a sixth of the way in, well under a third of it.
  EXPECT_NEAR(SmoothRise<1>::Share(1.5, 3.0), 0.5, 1e-12);
  EXPECT_LT(SmoothRise<1>::Share(0.5, 3.0), 0.1);
  EXPECT_LT(SmoothRise<1>::Share(1.0, 3.0), 0.3);
  // In the first second NVIDIA's pull, on a joint free to follow it, covers about four fifths.
  // The path covers each third of the rise in turn: about a quarter, a half, a quarter.
  EXPECT_NEAR(SmoothRise<1>::Share(1.0, 3.0), 7.0 / 27.0, 1e-12);
  EXPECT_NEAR(SmoothRise<1>::Share(2.0, 3.0) - SmoothRise<1>::Share(1.0, 3.0), 13.0 / 27.0, 1e-12);
}

TEST(SmoothRise, StartsAndEndsAtRest) {
  const double dt = 1e-4;
  const double at_start = (SmoothRise<1>::Share(dt, 3.0) - SmoothRise<1>::Share(0.0, 3.0)) / dt;
  const double at_end = (SmoothRise<1>::Share(3.0, 3.0) - SmoothRise<1>::Share(3.0 - dt, 3.0)) / dt;
  EXPECT_LT(at_start, 1e-3);
  EXPECT_LT(at_end, 1e-3);
  // And never goes past the default pose on the way.
  for (int k = 0; k <= 300; ++k) {
    const double share = SmoothRise<1>::Share(k * 0.01, 3.0);
    EXPECT_GE(share, 0.0);
    EXPECT_LE(share, 1.0);
  }
}

TEST(SmoothRise, AResetIsAsBeforeAnyRise) {
  SmoothRise<2> rise;
  rise.Begin({1.0, 2.0});
  rise.Reset();
  EXPECT_FALSE(rise.Begun());
}

TEST(SmoothRise, ARiseOfNoTimeIsAtTheDefaultPoseAtOnce) {
  EXPECT_DOUBLE_EQ(SmoothRise<1>::Share(0.0, 0.0), 1.0);
}

}  // namespace
