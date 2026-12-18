#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "../include/math_utils.hpp"
#include "../include/stand_back.hpp"

namespace {

constexpr double kDeg = M_PI / 180.0;

TEST(StandBack, NothingWhenNoAmountIsGiven) {
  StandBack none;
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(none.Step(0.02, true), 0.0);
  }
  std::array<double, 4> joints = {0.1, 0.2, 0.3, 0.4};
  none.AddToAnkles(joints.data(), joints.size(), std::array<int, 2>{1, 2});
  EXPECT_EQ(joints[1], 0.2);
  EXPECT_EQ(joints[2], 0.3);
}

TEST(StandBack, ComesInOverItsFadeWhileStandingAndNoFurther) {
  StandBack back(4.0 * kDeg, 1.0);
  EXPECT_EQ(back.Now(), 0.0);
  for (int i = 0; i < 25; ++i) back.Step(0.02, true);       // half a second
  EXPECT_NEAR(back.Now(), 2.0 * kDeg, 1e-9);
  for (int i = 0; i < 100; ++i) back.Step(0.02, true);      // long after
  EXPECT_NEAR(back.Now(), 4.0 * kDeg, 1e-12);
}

TEST(StandBack, GoesOutAsFastWhenAskedToDoAnythingElse) {
  StandBack back(4.0 * kDeg, 1.0);
  for (int i = 0; i < 100; ++i) back.Step(0.02, true);
  for (int i = 0; i < 25; ++i) back.Step(0.02, false);
  EXPECT_NEAR(back.Now(), 2.0 * kDeg, 1e-9);
  for (int i = 0; i < 100; ++i) back.Step(0.02, false);
  EXPECT_EQ(back.Now(), 0.0);
}

TEST(StandBack, ResetIsAsAtTheStartOfARun) {
  StandBack back(4.0 * kDeg, 1.0);
  for (int i = 0; i < 100; ++i) back.Step(0.02, true);
  back.Reset();
  EXPECT_EQ(back.Now(), 0.0);
  back.Step(0.02, true);
  EXPECT_NEAR(back.Now(), 4.0 * kDeg * 0.02, 1e-12);       // and comes in again from nothing
}

TEST(StandBack, OpensOnlyTheAnklesItIsToldOf) {
  StandBack back(4.0 * kDeg, 1.0);
  for (int i = 0; i < 100; ++i) back.Step(0.02, true);
  std::array<double, 29> joints{};
  back.AddToAnkles(joints.data(), joints.size(), std::array<int, 2>{13, 14});
  for (int i = 0; i < 29; ++i) {
    EXPECT_NEAR(joints[i], (i == 13 || i == 14) ? 4.0 * kDeg : 0.0, 1e-12) << "joint " << i;
  }
  // A place outside the frame is passed over.
  std::array<double, 3> few{};
  back.AddToAnkles(few.data(), few.size(), std::array<int, 2>{13, 14});
  EXPECT_EQ(few[0], 0.0);
}

TEST(StandBack, TipsTheRootBackAboutItsOwnLateralAxis) {
  // Upright and facing +x: the root's up (z) leans toward -x, by the amount.
  const std::array<double, 4> level = {1.0, 0.0, 0.0, 0.0};
  const auto tipped = StandBack::TippedBack(level, 4.0 * kDeg);
  const auto r = quat_to_rotation_matrix_d(tipped);
  // Third column: where the root's own z points, in the world.
  EXPECT_NEAR(r[0][2], -std::sin(4.0 * kDeg), 1e-12);
  EXPECT_NEAR(r[1][2], 0.0, 1e-12);
  EXPECT_NEAR(r[2][2], std::cos(4.0 * kDeg), 1e-12);
  // As NVIDIA's own product of quaternions has it.
  const auto by_theirs = quat_mul_d(level, quat_from_angle_axis_d(-4.0 * kDeg, std::array<double, 3>{0.0, 1.0, 0.0}));
  for (int i = 0; i < 4; ++i) EXPECT_NEAR(tipped[i], by_theirs[i], 1e-12);
}

TEST(StandBack, TipsBackAboutTheRootsOwnAxisWhicheverWayItFaces) {
  // Facing +y (turned 90 degrees about z): back is toward -y.
  const auto facing_y = euler_z_to_quat_d(M_PI / 2.0);
  const auto r = quat_to_rotation_matrix_d(StandBack::TippedBack(facing_y, 4.0 * kDeg));
  EXPECT_NEAR(r[0][2], 0.0, 1e-12);
  EXPECT_NEAR(r[1][2], -std::sin(4.0 * kDeg), 1e-12);
  // And nothing changes with no amount.
  const auto same = StandBack::TippedBack(facing_y, 0.0);
  for (int i = 0; i < 4; ++i) EXPECT_EQ(same[i], facing_y[i]);
}

}  // namespace
