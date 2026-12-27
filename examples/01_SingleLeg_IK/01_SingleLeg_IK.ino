// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <HexaGrav.h>

using namespace hexagrav;

void setup() {
  Serial.begin(115200);
  const HexapodConfig cfg = makeDefaultHexapodConfig(GravityPreset::Earth);

  const Vec3 targetLocal(0.145f, 0.025f, -0.105f);
  const IkResult ik = Kinematics::inverseKinematicsLocal(targetLocal, cfg.legGeometry);
  const FkResult fk =
      Kinematics::forwardKinematics(ik.angles, cfg.legGeometry, cfg.legMounts[0]);

  Serial.print(F("IK status="));
  Serial.print(static_cast<uint8_t>(ik.status));
  Serial.print(F(" q=(rad): "));
  Serial.print(ik.angles.coxaRad, 4);
  Serial.print(F(", "));
  Serial.print(ik.angles.femurRad, 4);
  Serial.print(F(", "));
  Serial.println(ik.angles.tibiaRad, 4);

  Serial.print(F("FK local (m): "));
  Serial.print(fk.footLocal.x, 4);
  Serial.print(F(", "));
  Serial.print(fk.footLocal.y, 4);
  Serial.print(F(", "));
  Serial.println(fk.footLocal.z, 4);

  // Demonstrate safe workspace clamping (zero NaN out of bounds).
  const Vec3 unreachable(5.0f, 0.0f, -5.0f);
  const IkResult clampedIk = Kinematics::inverseKinematicsLocal(unreachable, cfg.legGeometry);
  Serial.print(F("Unreachable clamped flag="));
  Serial.println(clampedIk.workspaceClamped ? F("true") : F("false"));
}

void loop() {
}
