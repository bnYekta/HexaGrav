// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include "SafetyGuard.h"

namespace hexagrav {

SafetyGuard::SafetyGuard() : initialized_(false), faultLatched_(false) {
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    prevPos_[i] = JointAngles();
  }
  for (uint8_t j = 0U; j < kTotalJoints; ++j) {
    prevVel_[j] = 0.0f;
  }
}

void SafetyGuard::reset(const JointAngles initialPose[kNumLegs]) {
  faultLatched_ = false;
  for (uint8_t j = 0U; j < kTotalJoints; ++j) {
    prevVel_[j] = 0.0f;
  }
  if (initialPose != nullptr) {
    for (uint8_t i = 0U; i < kNumLegs; ++i) {
      const float c = isFiniteFloat(initialPose[i].coxaRad) ? initialPose[i].coxaRad : 0.0f;
      const float f = isFiniteFloat(initialPose[i].femurRad) ? initialPose[i].femurRad : 0.0f;
      const float t = isFiniteFloat(initialPose[i].tibiaRad) ? initialPose[i].tibiaRad : 0.0f;
      prevPos_[i] = JointAngles(c, f, t);
    }
    initialized_ = true;
  } else {
    for (uint8_t i = 0U; i < kNumLegs; ++i) {
      prevPos_[i] = JointAngles();
    }
    initialized_ = false;
  }
}

void SafetyGuard::clearFault() {
  faultLatched_ = false;
}

SafetyStatus SafetyGuard::enforce(const JointAngles requested[kNumLegs],
                                  const HexapodConfig& cfg,
                                  float dtSec,
                                  const PowerBudgetReport* optionalPowerReport,
                                  JointAngles outSafe[kNumLegs]) {
  SafetyStatus status{};
  status.status = Status::Ok;
  status.appliedScale = 1.0f;

  if (requested == nullptr || outSafe == nullptr) {
    status.status = Status::InvalidConfig;
    faultLatched_ = true;
    status.faultLatched = true;
    return status;
  }

  // Verify every single joint input is finite before accepting any update.
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    if (!isFiniteFloat(requested[i].coxaRad) || !isFiniteFloat(requested[i].femurRad) ||
        !isFiniteFloat(requested[i].tibiaRad)) {
      if (cfg.safety.haltOnNonFiniteInput) {
        faultLatched_ = true;
      }
      for (uint8_t k = 0U; k < kNumLegs; ++k) {
        outSafe[k] = prevPos_[k];
      }
      status.faultLatched = faultLatched_;
      status.status = Status::NonFiniteInput;
      return status;
    }
  }

  if (!isFiniteFloat(dtSec) || dtSec <= 0.0f) {
    for (uint8_t k = 0U; k < kNumLegs; ++k) {
      outSafe[k] = prevPos_[k];
    }
    status.faultLatched = faultLatched_;
    status.status = Status::NonFiniteInput;
    return status;
  }

  if (faultLatched_) {
    for (uint8_t k = 0U; k < kNumLegs; ++k) {
      outSafe[k] = prevPos_[k];
    }
    status.faultLatched = true;
    status.status = Status::FaultTripped;
    return status;
  }

  if (!initialized_) {
    reset(requested);
  }

  float scale = 1.0f;
  if (optionalPowerReport != nullptr &&
      (optionalPowerReport->risk == BrownoutRiskLevel::Warning ||
       optionalPowerReport->risk == BrownoutRiskLevel::Critical)) {
    const float minScale = clampFloat(cfg.safety.maxCurrentThrottleGain, 0.1f, 1.0f);
    scale = clampFloat(optionalPowerReport->recommendedTorqueScale, minScale, 1.0f);
    status.thermalOrCurrentThrottled = (scale < 0.999f);
  }
  status.appliedScale = scale;

  const float maxVel = (isFiniteFloat(cfg.safety.maxJointVelocityRadPerSec) &&
                        cfg.safety.maxJointVelocityRadPerSec > 1.0e-3f)
                           ? cfg.safety.maxJointVelocityRadPerSec * scale
                           : 4.0f * scale;
  const float maxAccel = (isFiniteFloat(cfg.safety.maxJointAccelRadPerSec2) &&
                          cfg.safety.maxJointAccelRadPerSec2 > 1.0e-3f)
                             ? cfg.safety.maxJointAccelRadPerSec2 * scale
                             : 25.0f * scale;

  const float dt = clampFloat(dtSec, 1.0e-4f, 0.25f);
  uint8_t clampedCount = 0U;

  auto filterAxis = [&](float desired, float& prevP, float& prevV, float lo, float hi) -> float {
    float clampedTarget = clampFloat(desired, lo, hi);
    if (clampedTarget != desired) {
      ++clampedCount;
    }

    const float err = clampedTarget - prevP;
    const float absErr = hgFabs(err);
    const float brakeVel = hgSqrt(2.0f * maxAccel * absErr);
    float desiredVel = (brakeVel < maxVel) ? brakeVel : maxVel;
    if (err < 0.0f) {
      desiredVel = -desiredVel;
    }

    const float maxDv = maxAccel * dt;
    float nextVel = prevV + clampFloat(desiredVel - prevV, -maxDv, maxDv);
    nextVel = clampFloat(nextVel, -maxVel, maxVel);

    float nextPos = prevP + nextVel * dt;
    if ((err > 0.0f && nextPos > clampedTarget) || (err < 0.0f && nextPos < clampedTarget)) {
      nextPos = clampedTarget;
      nextVel = 0.0f;
    } else if (absErr <= 1.0e-5f && hgFabs(prevV) <= maxDv) {
      nextPos = clampedTarget;
      nextVel = 0.0f;
    }

    if (nextPos != clampedTarget) {
      // Track rate-clamping only when non-trivial lag occurs.
      if (hgFabs(nextPos - clampedTarget) > 0.02f) {
        status.status = Status::LimitExceeded;
      }
    }

    nextPos = clampFloat(nextPos, lo, hi);
    prevP = nextPos;
    prevV = nextVel;
    return nextPos;
  };

  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    const uint8_t baseIdx = static_cast<uint8_t>(i * kJointsPerLeg);
    const float cSafe = filterAxis(requested[i].coxaRad, prevPos_[i].coxaRad, prevVel_[baseIdx + 0U],
                                   cfg.legGeometry.coxaMinRad, cfg.legGeometry.coxaMaxRad);
    const float fSafe = filterAxis(requested[i].femurRad, prevPos_[i].femurRad, prevVel_[baseIdx + 1U],
                                   cfg.legGeometry.femurMinRad, cfg.legGeometry.femurMaxRad);
    const float tSafe = filterAxis(requested[i].tibiaRad, prevPos_[i].tibiaRad, prevVel_[baseIdx + 2U],
                                   cfg.legGeometry.tibiaMinRad, cfg.legGeometry.tibiaMaxRad);
    outSafe[i] = JointAngles(cSafe, fSafe, tSafe);
  }

  status.clampedJointCount = clampedCount;
  if (clampedCount > 0U && status.status == Status::Ok) {
    status.status = Status::TargetClamped;
  }
  return status;
}

}  // namespace hexagrav
