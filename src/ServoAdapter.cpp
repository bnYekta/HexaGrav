// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include "ServoAdapter.h"

namespace hexagrav {

CallbackServoAdapter::CallbackServoAdapter(ServoDriverCallback writeFn, void* context)
    : writeFn_(writeFn), context_(context), stopped_(false) {}

Status CallbackServoAdapter::writeJoint(uint8_t legIndex,
                                        uint8_t jointIndex,
                                        float targetAngleRad,
                                        float torqueFeedforwardNm,
                                        float estimatedCurrentA) {
  if (legIndex >= kNumLegs || jointIndex >= kJointsPerLeg) {
    return Status::InvalidIndex;
  }
  if (!isFiniteFloat(targetAngleRad) || !isFiniteFloat(torqueFeedforwardNm) ||
      !isFiniteFloat(estimatedCurrentA)) {
    return Status::NonFiniteInput;
  }
  if (stopped_) {
    return Status::FaultTripped;
  }
  if (writeFn_ == nullptr) {
    return Status::InvalidConfig;
  }
  return writeFn_(legIndex, jointIndex, targetAngleRad, torqueFeedforwardNm, estimatedCurrentA,
                  context_);
}

void CallbackServoAdapter::emergencyStop() {
  stopped_ = true;
}

PositionalServoMapper::OutputCommand PositionalServoMapper::mapAngle(
    float targetAngleRad,
    float torqueFeedforwardNm,
    const PositionalServoConfig& cfg) {
  OutputCommand out{};
  if (!isFiniteFloat(targetAngleRad) || !isFiniteFloat(torqueFeedforwardNm)) {
    out.compensatedAngleRad = cfg.centerAngleRad;
    out.normalizedUnit = 0.5f;
    out.pulseUs = 0.5f * (static_cast<float>(cfg.minPulseUs) + static_cast<float>(cfg.maxPulseUs));
    out.clamped = true;
    return out;
  }

  const float ffOffset = GravityComp::torqueToFeedforwardRad(
      torqueFeedforwardNm, cfg.servoStiffnessNmPerRad, cfg.maxSagCompensationRad);
  const float rawAngle = targetAngleRad + ffOffset + cfg.trimRad;
  const float lo = (cfg.minAngleRad < cfg.maxAngleRad) ? cfg.minAngleRad : cfg.maxAngleRad;
  const float hi = (cfg.maxAngleRad > lo) ? cfg.maxAngleRad : (lo + 1.0e-3f);
  const float clampedAngle = clampFloat(rawAngle, lo, hi);

  const float span = hi - lo;
  float norm = (span > 1.0e-5f) ? ((clampedAngle - lo) / span) : 0.5f;
  if (cfg.inverted) {
    norm = 1.0f - norm;
  }
  norm = clampFloat(norm, 0.0f, 1.0f);

  const float minUs = static_cast<float>(cfg.minPulseUs);
  const float maxUs = static_cast<float>(cfg.maxPulseUs);
  out.compensatedAngleRad = clampedAngle;
  out.normalizedUnit = norm;
  out.pulseUs = minUs + norm * (maxUs - minUs);
  out.clamped = (clampedAngle != rawAngle);
  return out;
}

Continuous360ServoMapper::Continuous360ServoMapper()
    : integralTerm_(0.0f), prevErrorRad_(0.0f), hasPrevError_(false) {}

void Continuous360ServoMapper::reset() {
  integralTerm_ = 0.0f;
  prevErrorRad_ = 0.0f;
  hasPrevError_ = false;
}

Continuous360ServoMapper::OutputCommand Continuous360ServoMapper::computeStep(
    float targetAngleRad,
    float measuredAngleRad,
    bool feedbackValid,
    float torqueFeedforwardNm,
    float dtSec,
    const Continuous360ServoConfig& cfg) {
  OutputCommand out{};
  const float stopUs = static_cast<float>(cfg.stopPulseUs);
  const float minUs = static_cast<float>(cfg.minPulseUs);
  const float maxUs = static_cast<float>(cfg.maxPulseUs);

  if (!feedbackValid || !isFiniteFloat(targetAngleRad) || !isFiniteFloat(measuredAngleRad) ||
      !isFiniteFloat(torqueFeedforwardNm) || !isFiniteFloat(dtSec) || dtSec <= 0.0f) {
    reset();
    out.normalizedSpeed = 0.0f;
    out.pulseUs = stopUs;
    out.wrappedErrorRad = 0.0f;
    out.withinTolerance = false;
    out.faultStop = true;
    return out;
  }

  const float err = wrapAnglePi(targetAngleRad - measuredAngleRad);
  out.wrappedErrorRad = err;

  const float tol = (isFiniteFloat(cfg.errorToleranceRad) && cfg.errorToleranceRad >= 0.0f)
                        ? cfg.errorToleranceRad
                        : 0.01f;
  if (hgFabs(err) <= tol && hgFabs(torqueFeedforwardNm) <= 1.0e-3f) {
    integralTerm_ *= 0.85f;
    prevErrorRad_ = err;
    hasPrevError_ = true;
    out.normalizedSpeed = 0.0f;
    out.pulseUs = stopUs;
    out.withinTolerance = true;
    out.faultStop = false;
    return out;
  }

  const float dt = clampFloat(dtSec, 1.0e-4f, 0.2f);
  const float windupLim = clampFloat(cfg.maxIntegralWindup, 0.0f, 1.0f);
  integralTerm_ = clampFloat(integralTerm_ + cfg.kiVelPerRadSec * err * dt, -windupLim, windupLim);

  float derr = 0.0f;
  if (hasPrevError_) {
    derr = (err - prevErrorRad_) / dt;
  }
  prevErrorRad_ = err;
  hasPrevError_ = true;

  const float pTerm = cfg.kpVelPerRad * err;
  const float dTerm = cfg.kdVelPerRadPerSec * derr;
  const float ffTerm = cfg.torqueFeedforwardGainPerNm * torqueFeedforwardNm;
  const float rawSpeed = clampFloat(pTerm + integralTerm_ + dTerm + ffTerm, -1.0f, 1.0f);

  out.normalizedSpeed = rawSpeed;
  out.withinTolerance = (hgFabs(err) <= tol);
  out.faultStop = false;

  const float db = static_cast<float>(cfg.deadbandHalfUs);
  if (hgFabs(rawSpeed) <= 1.0e-4f) {
    out.pulseUs = stopUs;
  } else if (rawSpeed > 0.0f) {
    const float spanPos = (maxUs > (stopUs + db)) ? (maxUs - (stopUs + db)) : 0.0f;
    out.pulseUs = clampFloat(stopUs + db + rawSpeed * spanPos, minUs, maxUs);
  } else {
    const float spanNeg = ((stopUs - db) > minUs) ? ((stopUs - db) - minUs) : 0.0f;
    out.pulseUs = clampFloat(stopUs - db + rawSpeed * spanNeg, minUs, maxUs);
  }

  return out;
}

}  // namespace hexagrav
