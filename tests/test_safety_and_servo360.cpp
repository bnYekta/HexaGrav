// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <cmath>
#include <cstdio>
#include <limits>
#include <hexagrav/HexaGrav.hpp>

using namespace hexagrav;

namespace {

int gFailures = 0;

void expectTrue(bool cond, const char* msg) {
  if (!cond) {
    std::printf("[FAIL] %s\n", msg);
    ++gFailures;
  }
}

void expectNear(float a, float b, float tol, const char* msg) {
  if (!std::isfinite(a) || !std::isfinite(b) || std::fabs(a - b) > tol) {
    std::printf("[FAIL] %s (got %.6f expected %.6f)\n", msg,
                static_cast<double>(a), static_cast<double>(b));
    ++gFailures;
  }
}

struct MockCapture {
  uint8_t callCount;
  float lastPulseUs;
};

Status mockDriver(uint8_t legIndex,
                  uint8_t jointIndex,
                  float targetAngleRad,
                  float torqueFeedforwardNm,
                  float estimatedCurrentA,
                  void* ctx) {
  (void)legIndex;
  (void)jointIndex;
  (void)estimatedCurrentA;
  auto* cap = static_cast<MockCapture*>(ctx);
  ++cap->callCount;
  const PositionalServoMapper::OutputCommand out =
      PositionalServoMapper::mapAngle(targetAngleRad, torqueFeedforwardNm, PositionalServoConfig());
  cap->lastPulseUs = out.pulseUs;
  return Status::Ok;
}

}  // namespace

int main() {
  const HexapodConfig cfg = makeDefaultHexapodConfig(GravityPreset::Earth);

  JointAngles initPose[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    initPose[i] = JointAngles(0.0f, 0.2f, -1.2f);
  }

  // 1. SafetyGuard slew rate limit & mechanical joint clamping.
  SafetyGuard guard;
  guard.reset(initPose);

  JointAngles aggressiveReq[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    aggressiveReq[i] = JointAngles(5.0f, 0.2f, -1.2f);  // Exceeds coxaMaxRad (0.85f).
  }

  JointAngles safeOut[kNumLegs];
  const SafetyStatus stClamp = guard.enforce(aggressiveReq, cfg, 0.02f, nullptr, safeOut);
  expectTrue(stClamp.clampedJointCount == kNumLegs, "SafetyGuard counts clamped coxa joints");
  expectTrue(safeOut[0].coxaRad <= cfg.legGeometry.coxaMaxRad && safeOut[0].coxaRad > 0.0f,
             "SafetyGuard rate-limits step toward clamped ceiling");

  // 2. NaN firewall latches fault and holds last safe position.
  JointAngles nanReq[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    nanReq[i] = initPose[i];
  }
  nanReq[3].tibiaRad = std::numeric_limits<float>::quiet_NaN();
  const float heldCoxa = safeOut[0].coxaRad;

  const SafetyStatus stNan = guard.enforce(nanReq, cfg, 0.02f, nullptr, safeOut);
  expectTrue(stNan.status == Status::NonFiniteInput, "NaN triggers NonFiniteInput");
  expectTrue(stNan.faultLatched && guard.isFaultLatched(), "NaN latches safety fault");
  expectNear(safeOut[0].coxaRad, heldCoxa, 1.0e-6f, "Latched fault holds previous safe pose");

  // Fault persists until cleared cleanly.
  const SafetyStatus stHeld = guard.enforce(initPose, cfg, 0.02f, nullptr, safeOut);
  expectTrue(stHeld.status == Status::FaultTripped, "Latched state blocks normal targets until reset");
  guard.clearFault();
  const SafetyStatus stCleared = guard.enforce(initPose, cfg, 0.02f, nullptr, safeOut);
  expectTrue(stCleared.status == Status::Ok, "clearFault restores operation");

  // 3. Brownout throttling reduces applied scale safely.
  PowerBudgetReport overload{};
  overload.risk = BrownoutRiskLevel::Critical;
  overload.recommendedTorqueScale = 0.55f;
  const SafetyStatus stThrottle = guard.enforce(initPose, cfg, 0.02f, &overload, safeOut);
  expectTrue(stThrottle.thermalOrCurrentThrottled, "Critical power report engages soft throttle");
  expectNear(stThrottle.appliedScale, 0.55f, 1.0e-4f, "Throttle scale matches recommendation");

  // 4. PositionalServoMapper & CallbackServoAdapter emergency stop.
  MockCapture cap{};
  CallbackServoAdapter adapter(mockDriver, &cap);
  expectTrue(adapter.writeJoint(0U, 1U, 0.3f, 0.5f, 0.7f) == Status::Ok, "Callback adapter writes cleanly");
  expectTrue(cap.callCount == 1U && cap.lastPulseUs > 1500.0f, "Positional mapper shifts pulse for positive rad + FF");
  adapter.emergencyStop();
  expectTrue(adapter.writeJoint(0U, 1U, 0.3f, 0.5f, 0.7f) == Status::FaultTripped,
             "emergencyStop blocks subsequent writes");

  // 5. Continuous360ServoMapper angle wrap across +-pi seam, deadband push, and fault neutral stop.
  Continuous360ServoMapper mapper360;
  Continuous360ServoConfig cfg360;

  // Shortest wrapped error from +3.05 rad toward -3.05 rad is +0.183 rad (+CCW), NOT -6.10 rad!
  const Continuous360ServoMapper::OutputCommand wrapCmd =
      mapper360.computeStep(-3.05f, 3.05f, true, 0.0f, 0.02f, cfg360);
  expectTrue(!wrapCmd.faultStop, "Valid feedback clears faultStop");
  expectTrue(wrapCmd.wrappedErrorRad > 0.0f && wrapCmd.wrappedErrorRad < 0.3f,
             "Wrapped shortest path crosses +pi -> -pi seam correctly");
  expectTrue(wrapCmd.pulseUs > static_cast<float>(cfg360.stopPulseUs + cfg360.deadbandHalfUs),
             "Positive error punches past positive deadband");

  // Invalid sensor feedback must force neutral neutral stop pulse immediately.
  const Continuous360ServoMapper::OutputCommand faultCmd =
      mapper360.computeStep(1.0f, 0.0f, false, 0.5f, 0.02f, cfg360);
  expectTrue(faultCmd.faultStop, "Invalid feedback sets faultStop");
  expectNear(faultCmd.normalizedSpeed, 0.0f, 1.0e-6f, "Fault commands zero normalized speed");
  expectNear(faultCmd.pulseUs, static_cast<float>(cfg360.stopPulseUs), 1.0e-4f,
             "Fault emits exact neutral stopPulseUs");

  std::printf("test_safety_and_servo360: failures=%d\n", gFailures);
  return gFailures == 0 ? 0 : 1;
}
