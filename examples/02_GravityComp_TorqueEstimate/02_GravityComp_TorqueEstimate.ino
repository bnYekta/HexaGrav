// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <HexaGrav.h>

using namespace hexagrav;

void setup() {
  Serial.begin(115200);
  const HexapodConfig cfg = makeDefaultHexapodConfig(GravityPreset::Earth);

  const Vec3 nominalFoot = GaitEngine::computeNominalFootBody(0U, cfg);
  const IkResult ik =
      Kinematics::inverseKinematicsBody(nominalFoot, cfg.legGeometry, cfg.legMounts[0]);

  JointAngles pose[kNumLegs];
  bool inStance[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    pose[i] = ik.angles;
    inStance[i] = true;
  }

  const GravityCompResult gRes =
      GravityComp::estimateHexapodTorques(pose, inStance, cfg, 0.0f, 0.0f);
  const PowerBudgetReport pwr = PowerBudget::evaluate(gRes, cfg.power);

  Serial.print(F("Total vertical load (N): "));
  Serial.println(gRes.totalSupportVerticalForceN, 2);
  Serial.print(F("Peak joint torque (Nm): "));
  Serial.println(gRes.peakJointTorqueNm, 4);
  Serial.print(F("Estimated 18-servo total current (A): "));
  Serial.println(pwr.totalCurrentA, 2);
  Serial.print(F("Estimated bus voltage (V): "));
  Serial.println(pwr.estimatedBusVoltageV, 2);

  const float femurFfRad = GravityComp::torqueToFeedforwardRad(
      gRes.torques[0].femurNm, 18.0f, 0.14f);
  Serial.print(F("Femur sag feedforward (rad): "));
  Serial.println(femurFfRad, 4);
}

void loop() {
}
