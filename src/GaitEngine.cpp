// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include "GaitEngine.h"

namespace hexagrav {

namespace {

// Leg order: 0:FR, 1:MR, 2:RR, 3:RL, 4:ML, 5:FL.
float getLegPhaseOffset(GaitType gait, uint8_t legIndex) {
  static constexpr float kTripodOffsets[kNumLegs] = {0.0f, 0.5f, 0.0f, 0.5f, 0.0f, 0.5f};
  static constexpr float kWaveOffsets[kNumLegs] = {
      0.0f / 6.0f, 1.0f / 6.0f, 2.0f / 6.0f, 3.0f / 6.0f, 4.0f / 6.0f, 5.0f / 6.0f};
  static constexpr float kRippleOffsets[kNumLegs] = {
      0.0f / 6.0f, 2.0f / 6.0f, 4.0f / 6.0f, 1.0f / 6.0f, 3.0f / 6.0f, 5.0f / 6.0f};

  if (legIndex >= kNumLegs) {
    return 0.0f;
  }
  switch (gait) {
    case GaitType::Tripod:
      return kTripodOffsets[legIndex];
    case GaitType::Wave:
      return kWaveOffsets[legIndex];
    case GaitType::Ripple:
      return kRippleOffsets[legIndex];
    case GaitType::Stand:
    default:
      return 0.0f;
  }
}

}  // namespace

GaitEngine::GaitEngine() : cyclePhase_(0.0f) {
  pitchSmoother_.reset(0.0f);
  rollSmoother_.reset(0.0f);
}

void GaitEngine::reset() {
  cyclePhase_ = 0.0f;
  pitchSmoother_.reset(0.0f);
  rollSmoother_.reset(0.0f);
}

float GaitEngine::getDutyFactor(GaitType gait) {
  switch (gait) {
    case GaitType::Stand:
      return 1.0f;
    case GaitType::Tripod:
      return 0.50f;
    case GaitType::Ripple:
      return 2.0f / 3.0f;
    case GaitType::Wave:
      return 5.0f / 6.0f;
    default:
      return 1.0f;
  }
}

Vec3 GaitEngine::computeNominalFootBody(uint8_t legIndex,
                                        const HexapodConfig& cfg,
                                        float bodyHeightOffsetM) {
  if (legIndex >= kNumLegs) {
    return Vec3();
  }
  const LegMountConfig& m = cfg.legMounts[legIndex];
  const float r = cfg.gait.nominalStanceRadiusM > 0.01f ? cfg.gait.nominalStanceRadiusM : 0.14f;
  const float hOff = isFiniteFloat(bodyHeightOffsetM) ? bodyHeightOffsetM : 0.0f;
  const float standZ = -(cfg.gait.nominalStandHeightM + hOff);

  return Vec3(m.mountPosM.x + r * hgCos(m.mountYawRad),
              m.mountPosM.y + r * hgSin(m.mountYawRad),
              m.mountPosM.z + standZ);
}

HexapodFootTargets GaitEngine::update(const GaitCommand& cmd,
                                      const HexapodConfig& cfg,
                                      float dtSec) {
  HexapodFootTargets out{};
  out.cyclePhase = cyclePhase_;
  out.stanceCount = 0U;

  const float dtClean =
      (isFiniteFloat(dtSec) && dtSec > 0.0f) ? clampFloat(dtSec, 0.0f, 0.2f) : 0.0f;

  const float vx = isFiniteFloat(cmd.vxNormalized) ? clampFloat(cmd.vxNormalized, -1.0f, 1.0f) : 0.0f;
  const float vy = isFiniteFloat(cmd.vyNormalized) ? clampFloat(cmd.vyNormalized, -1.0f, 1.0f) : 0.0f;
  const float wz = isFiniteFloat(cmd.wzNormalized) ? clampFloat(cmd.wzNormalized, -1.0f, 1.0f) : 0.0f;
  const float cmdPitch = isFiniteFloat(cmd.bodyPitchRad) ? clampFloat(cmd.bodyPitchRad, -0.45f, 0.45f) : 0.0f;
  const float cmdRoll = isFiniteFloat(cmd.bodyRollRad) ? clampFloat(cmd.bodyRollRad, -0.45f, 0.45f) : 0.0f;
  const float hOff = isFiniteFloat(cmd.bodyHeightOffsetM)
                         ? clampFloat(cmd.bodyHeightOffsetM, -0.06f, 0.06f)
                         : 0.0f;

  const float effPitch = (dtClean > 0.0f) ? pitchSmoother_.step(cmdPitch, 2.5f, 12.0f, dtClean)
                                          : cmdPitch;
  const float effRoll = (dtClean > 0.0f) ? rollSmoother_.step(cmdRoll, 2.5f, 12.0f, dtClean)
                                         : cmdRoll;

  const float deadband = clampFloat(cfg.gait.commandDeadband, 0.0f, 0.5f);
  const float motionIntensity = hgSqrt(vx * vx + vy * vy) + hgFabs(wz);
  const bool moving = (cmd.gait != GaitType::Stand) && (motionIntensity > deadband);

  if (!moving) {
    for (uint8_t i = 0U; i < kNumLegs; ++i) {
      Vec3 nom = computeNominalFootBody(i, cfg, hOff);
      const float levelDz = -(nom.x * hgSin(effPitch) * cfg.gait.bodyLevelingPitchGain) +
                            (nom.y * hgSin(effRoll) * cfg.gait.bodyLevelingRollGain);
      nom.z += levelDz;
      out.footBody[i] = nom;
      out.inStance[i] = true;
      ++out.stanceCount;
    }
    return out;
  }

  const float freq = isFiniteFloat(cfg.gait.stepFrequencyHz)
                         ? clampFloat(cfg.gait.stepFrequencyHz, 0.05f, 6.0f)
                         : 1.0f;
  cyclePhase_ = hgFmod(cyclePhase_ + freq * dtClean, 1.0f);
  if (cyclePhase_ < 0.0f) {
    cyclePhase_ += 1.0f;
  }
  out.cyclePhase = cyclePhase_;

  const float dutyStance = getDutyFactor(cmd.gait);
  const float swingFraction = 1.0f - dutyStance;
  const float halfStrideX = 0.5f * cfg.gait.maxStrideLengthM;
  const float halfStrideY = 0.5f * cfg.gait.maxLateralStrideM;
  const float halfYawRad = 0.5f * cfg.gait.maxYawStrideRad;
  const float liftH = isFiniteFloat(cfg.gait.stepLiftHeightM) && cfg.gait.stepLiftHeightM >= 0.0f
                          ? cfg.gait.stepLiftHeightM
                          : 0.03f;

  // Scale stride gently near deadband so creeping at low stick deflection is smooth.
  const float magScale = clampFloat(motionIntensity, 0.0f, 1.0f);

  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    float phi = hgFmod(cyclePhase_ + getLegPhaseOffset(cmd.gait, i), 1.0f);
    if (phi < 0.0f) {
      phi += 1.0f;
    }

    float prog = 0.0f;  // [-1.0 .. +1.0]: -1 rear touchdown end, +1 forward touchdown start.
    float liftRatio = 0.0f;
    bool stance = true;

    if (phi < swingFraction && swingFraction > 1.0e-4f) {
      // Swing phase: foot travels smoothly from -1 to +1 along motion arc while lifted.
      const float u = phi / swingFraction;
      const float eased = MotionProfile::quinticEase(u);
      prog = -1.0f + 2.0f * eased;
      liftRatio = MotionProfile::softSwingArch(u);
      stance = false;
    } else {
      // Stance phase: foot stays planted on terrain, pushing body forward (-1 .. +1 reversed).
      const float u = (phi - swingFraction) / (dutyStance > 1.0e-4f ? dutyStance : 1.0f);
      prog = 1.0f - 2.0f * clampFloat(u, 0.0f, 1.0f);
      liftRatio = 0.0f;
      stance = true;
    }

    const Vec3 nom = computeNominalFootBody(i, cfg, hOff);
    const float yawSpan = wz * halfYawRad * prog * magScale;
    const float cy = hgCos(yawSpan);
    const float sy = hgSin(yawSpan);

    // Rotate nominal stance footprint around robot yaw center, then add translational stride.
    const float rotX = nom.x * cy - nom.y * sy;
    const float rotY = nom.x * sy + nom.y * cy;
    const float dxTrans = vx * halfStrideX * prog * magScale;
    const float dyTrans = vy * halfStrideY * prog * magScale;
    const float levelDz = -(rotX * hgSin(effPitch) * cfg.gait.bodyLevelingPitchGain) +
                          (rotY * hgSin(effRoll) * cfg.gait.bodyLevelingRollGain);

    out.footBody[i] = Vec3(rotX + dxTrans, rotY + dyTrans, nom.z + liftH * liftRatio + levelDz);
    out.inStance[i] = stance;
    if (stance) {
      ++out.stanceCount;
    }
  }

  return out;
}

}  // namespace hexagrav
