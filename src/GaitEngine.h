// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_GAIT_ENGINE_H_
#define HEXAGRAV_GAIT_ENGINE_H_

#include "HexaGravConfig.h"
#include "MotionProfile.h"

namespace hexagrav {

/**
 * @brief Deterministic Tripod, Wave, Ripple, and Standing gait foot-target generator.
 *
 * Uses fixed-step phase integration (`dtSec`), zero-drift deadband settling when commands
 * are centered, C2-smooth quintic/sin^2 swing trajectories, and attitude compensation for
 * IMU body-leveling. Zero heap allocation.
 */
class GaitEngine {
 public:
  GaitEngine();

  /**
   * @brief Reset global phase and smooth idle transitions to neutral stance.
   */
  void reset();

  /**
   * @brief Advance gait state by `dtSec` and compute 6 body-frame foot targets.
   *
   * Leg index ordering follows config: `0:FR, 1:MR, 2:RR, 3:RL, 4:ML, 5:FL`.
   * Tripod pairs `(0, 2, 4)` and `(1, 3, 5)` have opposite phase (0.0 and 0.5).
   */
  HexapodFootTargets update(const GaitCommand& cmd, const HexapodConfig& cfg, float dtSec);

  /**
   * @brief Query nominal resting foot target in body frame for a single leg.
   */
  static Vec3 computeNominalFootBody(uint8_t legIndex,
                                     const HexapodConfig& cfg,
                                     float bodyHeightOffsetM = 0.0f);

  /**
   * @brief Query theoretical stance duty factor for a given gait mode in [0.5, 1.0].
   */
  static float getDutyFactor(GaitType gait);

  float cyclePhase() const { return cyclePhase_; }

 private:
  float cyclePhase_;
  MotionSmoother1D pitchSmoother_;
  MotionSmoother1D rollSmoother_;
};

}  // namespace hexagrav

#endif  // HEXAGRAV_GAIT_ENGINE_H_
