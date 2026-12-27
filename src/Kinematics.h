// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_KINEMATICS_H_
#define HEXAGRAV_KINEMATICS_H_

#include "HexaGravConfig.h"

namespace hexagrav {

/**
 * @brief Closed-form 3-DOF forward/inverse kinematics and analytical Jacobian solver.
 *
 * Frame convention:
 * - Leg-local frame has origin at the coxa vertical pivot, +X outward along the neutral mount
 *   ray, +Y left in the horizontal plane, and +Z upward.
 * - Body frame adds mount offset rotation `mountYawRad` around +Z and translation `mountPosM`.
 * - Joint angles are radians: `coxaRad` yaw about +Z, `femurRad` elevation from horizontal,
 *   and `tibiaRad` relative knee angle (typically negative for elbow-up standing).
 */
class Kinematics {
 public:
  /**
   * @brief Validate that geometric link lengths and limits are physically meaningful.
   */
  static bool isValidGeometry(const LegGeometryConfig& geom);

  /**
   * @brief Transform a point from body frame into leg-local coxa frame.
   */
  static Vec3 bodyToLegLocal(const Vec3& footBody, const LegMountConfig& mount);

  /**
   * @brief Transform a point from leg-local coxa frame back into body frame.
   */
  static Vec3 legLocalToBody(const Vec3& footLocal, const LegMountConfig& mount);

  /**
   * @brief Compute exact forward kinematics for one 3-DOF leg.
   */
  static FkResult forwardKinematics(const JointAngles& angles,
                                    const LegGeometryConfig& geom,
                                    const LegMountConfig& mount);

  /**
   * @brief Solve closed-form inverse kinematics for a target expressed in leg-local coordinates.
   *
   * Clamps workspace boundaries and denominators so non-reachable targets never emit NaN/Inf.
   */
  static IkResult inverseKinematicsLocal(const Vec3& footLocal,
                                         const LegGeometryConfig& geom);

  /**
   * @brief Solve closed-form inverse kinematics for a target expressed in body coordinates.
   */
  static IkResult inverseKinematicsBody(const Vec3& footBody,
                                        const LegGeometryConfig& geom,
                                        const LegMountConfig& mount);

  /**
   * @brief Compute the 3x3 translational Jacobian J = d(p_local)/d(q) for static torque mapping.
   */
  static Status computeJacobianLocal(const JointAngles& angles,
                                     const LegGeometryConfig& geom,
                                     Mat3* outJacobian);

  /**
   * @brief Compute determinant magnitude |det(J)| as a scalar manipulability / singularity metric.
   */
  static float manipulabilityIndex(const JointAngles& angles,
                                   const LegGeometryConfig& geom);

  /**
   * @brief Clamp joint angles strictly inside configured mechanical joint limits.
   */
  static JointAngles clampToLimits(const JointAngles& raw,
                                   const LegGeometryConfig& geom,
                                   bool* outWasClamped = nullptr);
};

}  // namespace hexagrav

#endif  // HEXAGRAV_KINEMATICS_H_
