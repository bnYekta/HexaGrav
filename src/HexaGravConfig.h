// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_CONFIG_H_
#define HEXAGRAV_CONFIG_H_

#include "HexaGravTypes.h"

namespace hexagrav {

/**
 * @brief Return gravitational acceleration magnitude (m/s^2) for a preset.
 */
inline float getGravityMagnitude(GravityPreset preset, float customGravityMps2 = 9.80665f) {
  switch (preset) {
    case GravityPreset::Earth:
      return 9.80665f;
    case GravityPreset::Moon:
      return 1.625f;
    case GravityPreset::Mars:
      return 3.72076f;
    case GravityPreset::Europa:
      return 1.315f;
    case GravityPreset::Ceres:
      return 0.28f;
    case GravityPreset::Custom:
      return isFiniteFloat(customGravityMps2) && customGravityMps2 >= 0.0f
                 ? customGravityMps2
                 : 9.80665f;
    default:
      return 9.80665f;
  }
}

/**
 * @brief Return lowercase ASCII label for logging/telemetry (no heap allocation).
 */
inline const char* getGravityPresetName(GravityPreset preset) {
  switch (preset) {
    case GravityPreset::Earth:
      return "Earth";
    case GravityPreset::Moon:
      return "Moon";
    case GravityPreset::Mars:
      return "Mars";
    case GravityPreset::Europa:
      return "Europa";
    case GravityPreset::Ceres:
      return "Ceres";
    case GravityPreset::Custom:
      return "Custom";
    default:
      return "Unknown";
  }
}

/**
 * @brief Mechanical mount position and neutral azimuth of a single leg in body frame.
 */
struct LegMountConfig {
  Vec3 mountPosM;
  float mountYawRad;
};

/**
 * @brief Mechanical link lengths, mass distribution, and joint limits for a generic 3-DOF leg.
 *
 * Units are meters, kilograms, and radians. Defaults represent a generic open-source
 * 6-legged benchtop reference geometry and can be overridden for any hardware platform.
 */
struct LegGeometryConfig {
  float coxaLengthM;
  float femurLengthM;
  float tibiaLengthM;

  float coxaMassKg;
  float femurMassKg;
  float tibiaMassKg;

  // Fraction of link length from proximal joint to link center of mass [0.0, 1.0].
  float coxaComRatio;
  float femurComRatio;
  float tibiaComRatio;

  float coxaMinRad;
  float coxaMaxRad;
  float femurMinRad;
  float femurMaxRad;
  float tibiaMinRad;
  float tibiaMaxRad;

  float reachSafetyMarginM;
};

/**
 * @brief Environmental gravity and dynamic load multiplier configuration.
 */
struct EnvironmentConfig {
  GravityPreset gravityPreset;
  float customGravityMps2;
  float verticalAccelLoadFactor;  // 1.0f = pure static gravity; >1.0f accounts for landing shock.

  float resolveGravity() const {
    const float g = getGravityMagnitude(gravityPreset, customGravityMps2);
    const float factor =
        (isFiniteFloat(verticalAccelLoadFactor) && verticalAccelLoadFactor >= 0.0f)
            ? verticalAccelLoadFactor
            : 1.0f;
    return g * factor;
  }
};

/**
 * @brief Electromechanical servo and power-rail parameters for current and brownout modeling.
 */
struct ActuatorPowerConfig {
  float torqueConstantNmPerA;
  float gearEfficiency;
  float staticFrictionTorqueNm;
  float noLoadCurrentPerServoA;
  float stallTorqueNm;
  float nominalBusVoltageV;
  float sourceInternalResistanceOhm;
  float brownoutCutoffVoltageV;
  float maxContinuousTotalCurrentA;
};

/**
 * @brief Kinematic/rate limits enforced by SafetyGuard.
 */
struct SafetyConfig {
  float maxJointVelocityRadPerSec;
  float maxJointAccelRadPerSec2;
  float maxCurrentThrottleGain;
  bool haltOnNonFiniteInput;
};

/**
 * @brief Parametric gait timing and spatial envelope configuration.
 */
struct GaitConfig {
  float nominalStanceRadiusM;
  float nominalStandHeightM;
  float maxStrideLengthM;
  float maxLateralStrideM;
  float maxYawStrideRad;
  float stepLiftHeightM;
  float stepFrequencyHz;
  float commandDeadband;
  float bodyLevelingPitchGain;
  float bodyLevelingRollGain;
};

/**
 * @brief Complete hardware-agnostic robot description owned by the caller.
 */
struct HexapodConfig {
  float bodyMassKg;
  float payloadMassKg;
  LegGeometryConfig legGeometry;
  LegMountConfig legMounts[kNumLegs];
  EnvironmentConfig environment;
  ActuatorPowerConfig power;
  SafetyConfig safety;
  GaitConfig gait;
};

/**
 * @brief Construct a validated, generic reference hexapod configuration (SI units).
 *
 * Replace link lengths, masses, mount coordinates, and motor constants with values
 * measured or specified for your own custom chassis and actuators.
 */
inline HexapodConfig makeDefaultHexapodConfig(
    GravityPreset preset = GravityPreset::Earth) {
  HexapodConfig cfg{};
  cfg.bodyMassKg = 1.45f;
  cfg.payloadMassKg = 0.25f;

  cfg.legGeometry.coxaLengthM = 0.045f;
  cfg.legGeometry.femurLengthM = 0.085f;
  cfg.legGeometry.tibiaLengthM = 0.145f;

  cfg.legGeometry.coxaMassKg = 0.065f;
  cfg.legGeometry.femurMassKg = 0.085f;
  cfg.legGeometry.tibiaMassKg = 0.055f;

  cfg.legGeometry.coxaComRatio = 0.50f;
  cfg.legGeometry.femurComRatio = 0.45f;
  cfg.legGeometry.tibiaComRatio = 0.42f;

  cfg.legGeometry.coxaMinRad = -0.85f;
  cfg.legGeometry.coxaMaxRad = 0.85f;
  cfg.legGeometry.femurMinRad = -1.35f;
  cfg.legGeometry.femurMaxRad = 1.35f;
  cfg.legGeometry.tibiaMinRad = -2.60f;
  cfg.legGeometry.tibiaMaxRad = -0.20f;
  cfg.legGeometry.reachSafetyMarginM = 0.002f;

  // Generic hexagonal mount ring: 0:FR, 1:MR, 2:RR, 3:RL, 4:ML, 5:FL.
  constexpr float fx = 0.095f;
  constexpr float fy = 0.065f;
  constexpr float mx = 0.000f;
  constexpr float my = 0.090f;
  cfg.legMounts[0] = {Vec3(fx, -fy, 0.0f), -kPi / 3.0f};
  cfg.legMounts[1] = {Vec3(mx, -my, 0.0f), -kPi / 2.0f};
  cfg.legMounts[2] = {Vec3(-fx, -fy, 0.0f), -2.0f * kPi / 3.0f};
  cfg.legMounts[3] = {Vec3(-fx, fy, 0.0f), 2.0f * kPi / 3.0f};
  cfg.legMounts[4] = {Vec3(mx, my, 0.0f), kPi / 2.0f};
  cfg.legMounts[5] = {Vec3(fx, fy, 0.0f), kPi / 3.0f};

  cfg.environment.gravityPreset = preset;
  cfg.environment.customGravityMps2 = 9.80665f;
  cfg.environment.verticalAccelLoadFactor = 1.0f;

  cfg.power.torqueConstantNmPerA = 1.15f;
  cfg.power.gearEfficiency = 0.82f;
  cfg.power.staticFrictionTorqueNm = 0.03f;
  cfg.power.noLoadCurrentPerServoA = 0.06f;
  cfg.power.stallTorqueNm = 2.45f;
  cfg.power.nominalBusVoltageV = 6.0f;
  cfg.power.sourceInternalResistanceOhm = 0.06f;
  cfg.power.brownoutCutoffVoltageV = 4.95f;
  cfg.power.maxContinuousTotalCurrentA = 10.0f;

  cfg.safety.maxJointVelocityRadPerSec = 5.5f;
  cfg.safety.maxJointAccelRadPerSec2 = 35.0f;
  cfg.safety.maxCurrentThrottleGain = 0.50f;
  cfg.safety.haltOnNonFiniteInput = true;

  cfg.gait.nominalStanceRadiusM = 0.140f;
  cfg.gait.nominalStandHeightM = 0.105f;
  cfg.gait.maxStrideLengthM = 0.060f;
  cfg.gait.maxLateralStrideM = 0.045f;
  cfg.gait.maxYawStrideRad = 0.22f;
  cfg.gait.stepLiftHeightM = 0.038f;
  cfg.gait.stepFrequencyHz = 1.25f;
  cfg.gait.commandDeadband = 0.03f;
  cfg.gait.bodyLevelingPitchGain = 1.0f;
  cfg.gait.bodyLevelingRollGain = 1.0f;

  return cfg;
}

}  // namespace hexagrav

#endif  // HEXAGRAV_CONFIG_H_
