#pragma once

#include <array>
#include <optional>
#include <span>
#include <string>
#include <string_view>

#include "robot_parameters.hpp"

struct MotorGainScaleConfig {
  std::array<std::optional<float>, G1_NUM_MOTOR> kp;
  std::array<std::optional<float>, G1_NUM_MOTOR> kd;
  // Upper-body motors that are sent the upper-body joint targets themselves,
  // in place of the policy's action, while such targets are given: the factor
  // each one's Kp and Kd are scaled by while it is. A motor with no direct Kp
  // factor (the default) always takes the policy's action.
  std::array<std::optional<float>, G1_NUM_MOTOR> direct_kp;
  std::array<std::optional<float>, G1_NUM_MOTOR> direct_kd;
};

std::optional<std::string> add_motor_gain_scale(
    std::string_view specification,
    std::span<std::optional<float>, G1_NUM_MOTOR> scales);

std::string format_motor_gain_scales(
    std::span<const std::optional<float>, G1_NUM_MOTOR> scales);

void apply_motor_gain_scales(const MotorGainScaleConfig& config,
                             MotorCommand& command);

// Moves each motor that has a direct Kp factor from the command the policy
// gave it towards `targets`, held with its own gains times the direct factors.
// `targets` and `shares` are by hardware motor index. A share of 0 leaves the
// policy's command as it is and 1 replaces it; between the two the position
// target and the gains are mixed in that proportion, so a motor can be eased
// from one to the other.
//
// The policy's gains are soft and its action leans against gravity to make up
// for it. A target sent as it is has nothing leaning for it, so it needs the
// stiffer gains to be reached.
void apply_direct_targets(const MotorGainScaleConfig& config,
                          std::span<const float, G1_NUM_MOTOR> targets,
                          std::span<const float, G1_NUM_MOTOR> shares,
                          MotorCommand& command);
