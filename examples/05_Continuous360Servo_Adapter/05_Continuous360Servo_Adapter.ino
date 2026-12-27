// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <HexaGrav.h>

using namespace hexagrav;

namespace {

Continuous360ServoMapper gServo360;
Continuous360ServoConfig gCfg360;
float gSimulatedMeasuredRad = 0.0f;
unsigned long gLastMs = 0UL;

}  // namespace

void setup() {
  Serial.begin(115200);
  gServo360.reset();
  gLastMs = millis();
}

void loop() {
  const unsigned long nowMs = millis();
  if (nowMs - gLastMs < 20UL) {
    return;
  }
  const float dt = static_cast<float>(nowMs - gLastMs) * 0.001f;
  gLastMs = nowMs;

  const float targetRad = 0.75f;
  const float loadTorqueNm = -0.32f;
  const Continuous360ServoMapper::OutputCommand cmd = gServo360.computeStep(
      targetRad, gSimulatedMeasuredRad, true, loadTorqueNm, dt, gCfg360);

  // Simple mock plant integration for serial demonstration.
  gSimulatedMeasuredRad = wrapAnglePi(gSimulatedMeasuredRad + cmd.normalizedSpeed * 2.5f * dt);

  Serial.print(F("err="));
  Serial.print(cmd.wrappedErrorRad, 3);
  Serial.print(F(" rad -> pulse="));
  Serial.print(cmd.pulseUs, 1);
  Serial.println(F(" us"));
}
