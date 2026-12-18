/**
 * @file stand_back.hpp
 * @brief Tips the reference pose back about the ankles while the robot is asked to stand still.
 *
 * Standing still, the policy tracks the planner's idle pose, and on a G1 that
 * pose puts the robot's weight well forward of its ankles: the ankle pitch
 * motors then hold a large torque for as long as the robot stands, and they
 * heat. Tipping the whole reference back about the ankles by a few degrees
 * moves the weight back over the feet.
 *
 * Two things in what the policy is given change, and nothing else:
 *  - the reference root orientation is turned back about its own lateral (y)
 *    axis by the amount (TippedBack);
 *  - the reference ankle pitch angles are opened by the same amount
 *    (AddToAnkles), so that the feet stay flat while the body above them
 *    tips back.
 *
 * The amount comes in, and goes out, at a steady rate: from nothing to the
 * most in `fade_s` seconds while the robot is asked to stand still, and back
 * to nothing as fast once it is asked to do anything else (to walk, to
 * squat). A most of zero leaves the reference untouched.
 */

#ifndef STAND_BACK_HPP
#define STAND_BACK_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

class StandBack {
 public:
  /**
   * @param most_rad How far back about the ankles while standing still, in radians. Zero or less: never.
   * @param fade_s   How long the amount takes to come in from nothing, or to go out. Kept above zero.
   */
  explicit StandBack(double most_rad = 0.0, double fade_s = 1.0)
      : most_(std::max(0.0, most_rad)), fade_s_(std::max(1e-3, fade_s)) {}

  /**
   * Advance by `dt` seconds. `standing` says whether the robot is asked to
   * stand still now. Returns the amount, in radians.
   */
  double Step(double dt, bool standing) {
    if (most_ <= 0.0) {
      return now_ = 0.0;
    }
    const double target = standing ? most_ : 0.0;
    const double step = most_ * std::max(0.0, dt) / fade_s_;
    if (now_ < target) {
      now_ = std::min(target, now_ + step);
    } else {
      now_ = std::max(target, now_ - step);
    }
    return now_;
  }

  /// As at the start of a run: nothing.
  void Reset() { now_ = 0.0; }

  /// The amount now, in radians.
  double Now() const { return now_; }

  /// The most it comes to, in radians.
  double Most() const { return most_; }

  /**
   * Open the ankle pitch angles of one frame of reference joint positions by
   * the amount: `joints` in the policy's order, `ankles` the places of the
   * ankle pitch joints in it.
   */
  template <std::size_t K>
  void AddToAnkles(double* joints, std::size_t count, const std::array<int, K>& ankles) const {
    if (now_ == 0.0) {
      return;
    }
    for (int place : ankles) {
      if (place >= 0 && static_cast<std::size_t>(place) < count) {
        joints[place] += now_;
      }
    }
  }

  /**
   * The reference root orientation `q` (w, x, y, z) turned back by `amount`
   * about its own lateral axis: q times a turn of -amount about y.
   */
  static std::array<double, 4> TippedBack(const std::array<double, 4>& q, double amount) {
    if (amount == 0.0) {
      return q;
    }
    const double half = -0.5 * amount;
    const double w2 = std::cos(half), y2 = std::sin(half);
    // q * (w2, 0, y2, 0)
    return {q[0] * w2 - q[2] * y2,
            q[1] * w2 - q[3] * y2,
            q[0] * y2 + q[2] * w2,
            q[3] * w2 + q[1] * y2};
  }

 private:
  double most_;
  double fade_s_;
  double now_ = 0.0;
};

#endif  // STAND_BACK_HPP
