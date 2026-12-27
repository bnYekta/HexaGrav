// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_SAFETY_GUARD_H_
#define HEXAGRAV_SAFETY_GUARD_H_

#include "HexaGravConfig.h"
#include "Kinematics.h"
#include "PowerBudget.h"

namespace hexagrav {

/**
 * @brief NaN/Inf firewall, velocity/acceleration rate limiter, and current/thermal throttler.
 *
 * Sits between inverse kinematics / gait targets and servo hardware adapters so out-of-range
 * commands, corrupted telemetry, or unstable steps cannot spike hardware servos.
 */
class SafetyGuard {
 public:
  SafetyGuard();

  /**
   * @brief Initialize filter state to neutral joint positions and clear any latched fault.
   */
  void reset(const JointAngles initialPose[kNumLegs]);

  /**
   * @brief Clear a latched non-finite fault once caller verifies inputs are healthy.
   */
  void clearFault();

  bool isFaultLatched() const { return faultLatched_; }

  /**
   * @brief Filter 6x3 joint targets through NaN/Inf validation, mechanical limits,
   *        angular velocity/acceleration slewing, and optional power-budget throttling.
   */
  SafetyStatus enforce(const JointAngles requested[kNumLegs],
                       const HexapodConfig& cfg,
                       float dtSec,
                       const PowerBudgetReport* optionalPowerReport,
                       JointAngles outSafe[kNumLegs]);

 private:
  JointAngles prevPos_[kNumLegs];
  float prevVel_[kTotalJoints];
  bool initialized_;
  bool faultLatched_;
};

}  // namespace hexagrav

#endif  // HEXAGRAV_SAFETY_GUARD_H_
