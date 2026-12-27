// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <cstdio>
#include <hexagrav/HexaGrav.hpp>

using namespace hexagrav;

int main() {
  const GravityPreset presets[] = {
      GravityPreset::Ceres,
      GravityPreset::Europa,
      GravityPreset::Moon,
      GravityPreset::Mars,
      GravityPreset::Earth,
  };

  std::printf("HexaGrav v%u.%u.%u - Multi-Planet Torque & Power Budget Demo\n",
              kVersionMajor, kVersionMinor, kVersionPatch);
  std::printf("------------------------------------------------------------------------\n");

  for (uint8_t idx = 0U; idx < 5U; ++idx) {
    HexapodConfig cfg = makeDefaultHexapodConfig(presets[idx]);
    GaitEngine gait;
    GaitCommand cmd;
    cmd.gait = GaitType::Tripod;
    cmd.vxNormalized = 0.5f;

    const HexapodFootTargets feet = gait.update(cmd, cfg, 0.02f);
    JointAngles pose[kNumLegs];
    for (uint8_t l = 0U; l < kNumLegs; ++l) {
      const IkResult ik = Kinematics::inverseKinematicsBody(
          feet.footBody[l], cfg.legGeometry, cfg.legMounts[l]);
      pose[l] = ik.angles;
    }

    const GravityCompResult grav =
        GravityComp::estimateHexapodTorques(pose, feet.inStance, cfg, 0.0f, 0.0f);
    const PowerBudgetReport pwr = PowerBudget::evaluate(grav, cfg.power);

    std::printf("%-7s | g=%6.3f m/s^2 | peak_tau=%6.4f Nm | I_bus=%5.2f A | V_bus=%.2f V\n",
                getGravityPresetName(presets[idx]),
                static_cast<double>(getGravityMagnitude(presets[idx])),
                static_cast<double>(grav.peakJointTorqueNm),
                static_cast<double>(pwr.totalCurrentA),
                static_cast<double>(pwr.estimatedBusVoltageV));
  }
  return 0;
}
