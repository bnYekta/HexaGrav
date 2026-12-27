// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <HexaGrav.h>

using namespace hexagrav;

void setup() {
  Serial.begin(115200);
  const GravityPreset presets[5] = {GravityPreset::Ceres, GravityPreset::Europa,
                                    GravityPreset::Moon, GravityPreset::Mars,
                                    GravityPreset::Earth};

  for (uint8_t p = 0U; p < 5U; ++p) {
    const HexapodConfig cfg = makeDefaultHexapodConfig(presets[p]);
    JointAngles pose[kNumLegs];
    bool stance[kNumLegs];
    for (uint8_t i = 0U; i < kNumLegs; ++i) {
      const Vec3 foot = GaitEngine::computeNominalFootBody(i, cfg);
      pose[i] =
          Kinematics::inverseKinematicsBody(foot, cfg.legGeometry, cfg.legMounts[i]).angles;
      stance[i] = true;
    }

    const GravityCompResult grav = GravityComp::estimateHexapodTorques(pose, stance, cfg);
    const PowerBudgetReport pwr = PowerBudget::evaluate(grav, cfg.power);

    Serial.print(getGravityPresetName(presets[p]));
    Serial.print(F(" | g="));
    Serial.print(getGravityMagnitude(presets[p]), 3);
    Serial.print(F(" m/s^2 | peak_tau="));
    Serial.print(grav.peakJointTorqueNm, 4);
    Serial.print(F(" Nm | total_I="));
    Serial.print(pwr.totalCurrentA, 2);
    Serial.println(F(" A"));
  }
}

void loop() {
}
