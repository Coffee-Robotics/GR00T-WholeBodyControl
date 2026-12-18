/**
 * @file smooth_rise.hpp
 * @brief The rise to the default pose as a path from where each joint was as it began.
 *
 * In INIT the controller sends each joint, on every tick, a target part of the
 * way from where that joint is now to the default pose, the part growing from
 * nothing to all over the rise. At full stiffness that is a pull which grows,
 * not a path: a joint that is free to move (a robot hanging from a gantry or
 * a band) goes most of the way as soon as the pull is enough. In MuJoCo the
 * knees of a hanging G1 went four fifths of their way in the first of the
 * three seconds, and hardly moved in the last.
 *
 * SmoothRise keeps where each joint was as the rise began, and sends it along
 * the straight path from there to the default pose, eased in and out
 * (smoothstep): it starts and ends at rest, and covers the way evenly over
 * the whole rise.
 */

#ifndef SMOOTH_RISE_HPP
#define SMOOTH_RISE_HPP

#include <algorithm>
#include <array>
#include <cstddef>

template <std::size_t N>
class SmoothRise {
 public:
  /// Keep `from`, where each joint is as the rise begins.
  void Begin(const std::array<double, N>& from) {
    from_ = from;
    begun_ = true;
  }

  /// Whether a rise has been begun since the last Reset().
  bool Begun() const { return begun_; }

  /// As before any rise.
  void Reset() { begun_ = false; }

  /// Share of the way covered `elapsed` seconds into a rise of `duration`: 0 to 1, eased in and out.
  static double Share(double elapsed, double duration) {
    if (duration <= 0.0) {
      return 1.0;
    }
    const double u = std::clamp(elapsed / duration, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
  }

  /// Where joint `i` is sent `elapsed` seconds into a rise of `duration` toward `to`.
  double Target(std::size_t i, double to, double elapsed, double duration) const {
    const double share = Share(elapsed, duration);
    return from_[i] * (1.0 - share) + to * share;
  }

 private:
  std::array<double, N> from_{};
  bool begun_ = false;
};

#endif  // SMOOTH_RISE_HPP
