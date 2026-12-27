// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_MOTION_PROFILE_H_
#define HEXAGRAV_MOTION_PROFILE_H_

#include "HexaGravTypes.h"

namespace hexagrav {

/**
 * @brief Discrete bilinear digital low-pass filter for sensor/reference smoothing.
 */
class LowPassFilter {
 public:
  LowPassFilter();

  void reset(float initialValue = 0.0f);

  /**
   * @brief Filter scalar input `sample` using cutoff `cutoffHz` over timestep `dtSec`.
   */
  float update(float sample, float cutoffHz, float dtSec);

  float value() const { return prevOut_; }

 private:
  float prevIn_;
  float prevOut_;
  bool initialized_;
};

/**
 * @brief Jerk-bounded 1D trajectory follower with velocity and acceleration constraints.
 */
class MotionSmoother1D {
 public:
  MotionSmoother1D();

  void reset(float initialPos = 0.0f);

  /**
   * @brief Advance position toward `targetPos` respecting `maxVel` and `maxAccel`.
   */
  float step(float targetPos, float maxVel, float maxAccel, float dtSec);

  float position() const { return pos_; }
  float velocity() const { return vel_; }

 private:
  float pos_;
  float vel_;
  bool initialized_;
};

/**
 * @brief Analytical curve primitives and C1/C2 phase-blending interpolators.
 */
class MotionProfile {
 public:
  /**
   * @brief C1-continuous cubic Hermite ease function: s(u) = 3u^2 - 2u^3 for u in [0, 1].
   */
  static float cubicEase(float u);

  /**
   * @brief C2-continuous minimum-jerk quintic ease: s(u) = 10u^3 - 15u^4 + 6u^5 for u in [0, 1].
   *
   * Zero first and second derivatives at endpoints u = 0 and u = 1 eliminate ground-impact jerk.
   */
  static float quinticEase(float u);

  /**
   * @brief Smooth raised arch height curve in [0, 1] peaking smoothly at u = 0.5.
   *
   * Uses sin^2(pi * u) = 0.5 * (1 - cos(2*pi*u)) which guarantees zero vertical velocity
   * at liftoff (u = 0) and touchdown (u = 1) to protect servo gearboxes.
   */
  static float softSwingArch(float u);

  /**
   * @brief Evaluate a 3D quadratic Bezier curve across three control points for u in [0, 1].
   */
  static Vec3 evalQuadraticBezier(const Vec3& p0, const Vec3& p1, const Vec3& p2, float u);

  /**
   * @brief Evaluate a 3D cubic Bezier curve across four control points for u in [0, 1].
   */
  static Vec3 evalCubicBezier(const Vec3& p0,
                              const Vec3& p1,
                              const Vec3& p2,
                              const Vec3& p3,
                              float u);

  /**
   * @brief Blend smoothly between two 3D foot positions using quintic minimum-jerk timing.
   */
  static Vec3 blendFootTarget(const Vec3& startFoot, const Vec3& endFoot, float u);
};

}  // namespace hexagrav

#endif  // HEXAGRAV_MOTION_PROFILE_H_
