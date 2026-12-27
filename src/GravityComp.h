// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_GRAVITY_COMP_H_
#define HEXAGRAV_GRAVITY_COMP_H_

#include "HexaGravConfig.h"
#include "Kinematics.h"

namespace hexagrav {

/**
 * @brief Static and quasi-static per-joint gravitational torque and feedforward estimator.
 *
 * Computes joint torques required to counter both:
 *   1. Self-weight of coxa, femur, and tibia links at their configured CoM ratios, and
 *   2. Shared body + payload gravitational reaction force across stance legs (`J^T * F`),
 * across arbitrary body tilt (pitch/roll) and planetary gravity presets (Earth, Moon, Mars,
 * Europa, Ceres, or custom g).
 */
class GravityComp {
 public:
  /**
   * @brief Compute gravity vector expressed in body frame (N/kg) given roll & pitch.
   */
  static Vec3 computeBodyGravityVector(float gravityMps2,
                                       float bodyPitchRad = 0.0f,
                                       float bodyRollRad = 0.0f);

  /**
   * @brief Rotate a body-frame force/gravity vector into a specific leg's local frame.
   */
  static Vec3 rotateBodyVecToLegLocal(const Vec3& bodyVec, float mountYawRad);

  /**
   * @brief Estimate static holding torques (N*m) for one leg given joint angles and stance share.
   *
   * @param angles Current or target joint angles in radians.
   * @param cfg Full robot configuration (geometry, masses, environment gravity).
   * @param legIndex Leg index in [0, 5].
   * @param bodyLoadShareFraction Fraction of (body + payload) mass supported by this leg
   *        (`0.0f` during swing, `1.0f / stanceCount` during nominal symmetric stance).
   * @param bodyPitchRad Body pitch angle in radians.
   * @param bodyRollRad Body roll angle in radians.
   * @return JointTorques Needed actuator torque vector in N*m (coxa, femur, tibia).
   */
  static JointTorques estimateLegTorques(const JointAngles& angles,
                                         const HexapodConfig& cfg,
                                         uint8_t legIndex,
                                         float bodyLoadShareFraction,
                                         float bodyPitchRad = 0.0f,
                                         float bodyRollRad = 0.0f);

  /**
   * @brief Estimate static holding torques across all 6 legs cleanly using stance contact states.
   */
  static GravityCompResult estimateHexapodTorques(const JointAngles angles[kNumLegs],
                                                 const bool inStance[kNumLegs],
                                                 const HexapodConfig& cfg,
                                                 float bodyPitchRad = 0.0f,
                                                 float bodyRollRad = 0.0f);

  /**
   * @brief Map torque (N*m) to steady-state position feedforward compensation offset (rad).
   *
   * Accounts for finite servo proportional stiffness / gear train compliance under gravity sag.
   */
  static float torqueToFeedforwardRad(float torqueNm,
                                      float servoStiffnessNmPerRad,
                                      float maxCompensationRad = 0.18f);
};

}  // namespace hexagrav

#endif  // HEXAGRAV_GRAVITY_COMP_H_
