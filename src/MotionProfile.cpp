// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include "MotionProfile.h"

namespace hexagrav {

LowPassFilter::LowPassFilter() : prevIn_(0.0f), prevOut_(0.0f), initialized_(false) {}

void LowPassFilter::reset(float initialValue) {
  const float clean = isFiniteFloat(initialValue) ? initialValue : 0.0f;
  prevIn_ = clean;
  prevOut_ = clean;
  initialized_ = true;
}

float LowPassFilter::update(float sample, float cutoffHz, float dtSec) {
  if (!isFiniteFloat(sample)) {
    return prevOut_;
  }
  if (!initialized_) {
    reset(sample);
    return prevOut_;
  }
  if (!isFiniteFloat(cutoffHz) || !isFiniteFloat(dtSec) || cutoffHz <= 0.0f ||
      dtSec <= 0.0f) {
    return prevOut_;
  }

  // Bilinear (Tustin) transformation: H(s) = w_c / (s + w_c).
  const float omegaDt = kTwoPi * cutoffHz * dtSec;
  const float denom = 2.0f + omegaDt;
  const float a = (2.0f - omegaDt) / denom;
  const float b = omegaDt / denom;

  const float out = a * prevOut_ + b * sample + b * prevIn_;
  prevIn_ = sample;
  prevOut_ = isFiniteFloat(out) ? out : prevOut_;
  return prevOut_;
}

MotionSmoother1D::MotionSmoother1D() : pos_(0.0f), vel_(0.0f), initialized_(false) {}

void MotionSmoother1D::reset(float initialPos) {
  pos_ = isFiniteFloat(initialPos) ? initialPos : 0.0f;
  vel_ = 0.0f;
  initialized_ = true;
}

float MotionSmoother1D::step(float targetPos, float maxVel, float maxAccel, float dtSec) {
  if (!isFiniteFloat(targetPos) || !isFiniteFloat(maxVel) ||
      !isFiniteFloat(maxAccel) || !isFiniteFloat(dtSec) || dtSec <= 0.0f) {
    return pos_;
  }
  if (!initialized_) {
    reset(targetPos);
    return pos_;
  }

  const float vLim = (maxVel > 1.0e-5f) ? maxVel : 1.0e-5f;
  const float aLim = (maxAccel > 1.0e-5f) ? maxAccel : 1.0e-5f;

  const float err = targetPos - pos_;
  // Stopping-distance velocity envelope: v_stop = sqrt(2 * a * |err|).
  const float absErr = hgFabs(err);
  const float vBrake = hgSqrt(2.0f * aLim * absErr);
  float vDes = (vBrake < vLim) ? vBrake : vLim;
  if (err < 0.0f) {
    vDes = -vDes;
  }

  // Exact snap when within one timestep stopping wedge to avoid limit cycles.
  const float maxDeltaVel = aLim * dtSec;
  if (absErr <= 0.5f * aLim * dtSec * dtSec && hgFabs(vel_) <= maxDeltaVel) {
    pos_ = targetPos;
    vel_ = 0.0f;
    return pos_;
  }

  const float dv = clampFloat(vDes - vel_, -maxDeltaVel, maxDeltaVel);
  vel_ = clampFloat(vel_ + dv, -vLim, vLim);
  const float nextPos = pos_ + vel_ * dtSec;

  // Prevent target overshoot on deceleration.
  if ((err > 0.0f && nextPos > targetPos) || (err < 0.0f && nextPos < targetPos)) {
    pos_ = targetPos;
    vel_ = 0.0f;
  } else {
    pos_ = nextPos;
  }
  return pos_;
}

float MotionProfile::cubicEase(float u) {
  const float x = clampFloat(u, 0.0f, 1.0f);
  return x * x * (3.0f - 2.0f * x);
}

float MotionProfile::quinticEase(float u) {
  const float x = clampFloat(u, 0.0f, 1.0f);
  const float x3 = x * x * x;
  return x3 * (10.0f + x * (-15.0f + 6.0f * x));
}

float MotionProfile::softSwingArch(float u) {
  const float x = clampFloat(u, 0.0f, 1.0f);
  const float s = hgSin(kPi * x);
  return s * s;
}

Vec3 MotionProfile::evalQuadraticBezier(const Vec3& p0,
                                        const Vec3& p1,
                                        const Vec3& p2,
                                        float u) {
  if (!isFiniteVec3(p0) || !isFiniteVec3(p1) || !isFiniteVec3(p2)) {
    return Vec3();
  }
  const float t = clampFloat(u, 0.0f, 1.0f);
  const float omt = 1.0f - t;
  const float w0 = omt * omt;
  const float w1 = 2.0f * omt * t;
  const float w2 = t * t;
  return Vec3(w0 * p0.x + w1 * p1.x + w2 * p2.x,
              w0 * p0.y + w1 * p1.y + w2 * p2.y,
              w0 * p0.z + w1 * p1.z + w2 * p2.z);
}

Vec3 MotionProfile::evalCubicBezier(const Vec3& p0,
                                    const Vec3& p1,
                                    const Vec3& p2,
                                    const Vec3& p3,
                                    float u) {
  if (!isFiniteVec3(p0) || !isFiniteVec3(p1) || !isFiniteVec3(p2) || !isFiniteVec3(p3)) {
    return Vec3();
  }
  const float t = clampFloat(u, 0.0f, 1.0f);
  const float omt = 1.0f - t;
  const float omt2 = omt * omt;
  const float t2 = t * t;
  const float w0 = omt2 * omt;
  const float w1 = 3.0f * omt2 * t;
  const float w2 = 3.0f * omt * t2;
  const float w3 = t2 * t;
  return Vec3(w0 * p0.x + w1 * p1.x + w2 * p2.x + w3 * p3.x,
              w0 * p0.y + w1 * p1.y + w2 * p2.y + w3 * p3.y,
              w0 * p0.z + w1 * p1.z + w2 * p2.z + w3 * p3.z);
}

Vec3 MotionProfile::blendFootTarget(const Vec3& startFoot, const Vec3& endFoot, float u) {
  if (!isFiniteVec3(startFoot) || !isFiniteVec3(endFoot)) {
    return Vec3();
  }
  const float s = quinticEase(u);
  return Vec3(startFoot.x + (endFoot.x - startFoot.x) * s,
              startFoot.y + (endFoot.y - startFoot.y) * s,
              startFoot.z + (endFoot.z - startFoot.z) * s);
}

}  // namespace hexagrav
