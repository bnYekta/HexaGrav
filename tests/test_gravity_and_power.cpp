// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <cmath>
#include <cstdio>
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

}  // namespace

int main() {
  const GravityPreset planets[5] = {
      GravityPreset::Ceres,
      GravityPreset::Europa,
      GravityPreset::Moon,
      GravityPreset::Mars,
      GravityPreset::Earth,
  };

  JointAngles pose[kNumLegs];
  bool tripodStance[kNumLegs] = {true, false, true, false, true, false};

  const HexapodConfig baseCfg = makeDefaultHexapodConfig(GravityPreset::Earth);
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    const Vec3 nomFoot = GaitEngine::computeNominalFootBody(i, baseCfg);
    pose[i] =
        Kinematics::inverseKinematicsBody(nomFoot, baseCfg.legGeometry, baseCfg.legMounts[i]).angles;
  }

  float prevPeakTorque = -1.0f;
  float prevTotalCurrent = -1.0f;
  float prevVertForce = -1.0f;
  float earthTotalCurrent = 0.0f;
  float moonTotalCurrent = 0.0f;

  // 1. Strict gravity monotonicity: Ceres < Europa < Moon < Mars < Earth.
  for (uint8_t p = 0U; p < 5U; ++p) {
    const HexapodConfig cfg = makeDefaultHexapodConfig(planets[p]);
    const GravityCompResult grav =
        GravityComp::estimateHexapodTorques(pose, tripodStance, cfg, 0.0f, 0.0f);
    const PowerBudgetReport pwr = PowerBudget::evaluate(grav, cfg.power);

    expectTrue(grav.status == Status::Ok, "GravityComp returned Ok");
    expectTrue(grav.peakJointTorqueNm > prevPeakTorque, "Peak torque strictly increases with gravity");
    expectTrue(pwr.totalCurrentA > prevTotalCurrent, "Bus current strictly increases with gravity");
    expectTrue(grav.totalSupportVerticalForceN > prevVertForce, "Vertical support force increases with gravity");

    // Stance leg carries higher femur holding magnitude than identical swing leg.
    expectTrue(std::fabs(grav.torques[0].femurNm) > std::fabs(grav.torques[1].femurNm) * 2.0f,
               "Stance femur torque significantly exceeds swing self-weight torque");

    prevPeakTorque = grav.peakJointTorqueNm;
    prevTotalCurrent = pwr.totalCurrentA;
    prevVertForce = grav.totalSupportVerticalForceN;

    if (planets[p] == GravityPreset::Earth) earthTotalCurrent = pwr.totalCurrentA;
    if (planets[p] == GravityPreset::Moon) moonTotalCurrent = pwr.totalCurrentA;
  }
  // Verify dynamic load current scales properly (~6x gravity ratio Earth/Moon above base draw).
  const float baseDrawAll =
      static_cast<float>(kTotalJoints) *
      (baseCfg.power.noLoadCurrentPerServoA +
       baseCfg.power.staticFrictionTorqueNm /
           (baseCfg.power.torqueConstantNmPerA * baseCfg.power.gearEfficiency));
  const float earthDynCurrent = earthTotalCurrent - baseDrawAll;
  const float moonDynCurrent = moonTotalCurrent - baseDrawAll;
  expectTrue(earthDynCurrent > moonDynCurrent * 5.0f,
             "Earth dynamic load current scales ~6x above Moon");

  // 2. Tilted chassis generates non-zero coxa torque (flat level -> coxa torque near zero on mount axis).
  const JointTorques flatTau = GravityComp::estimateLegTorques(pose[0], baseCfg, 0U, 1.0f / 3.0f, 0.0f, 0.0f);
  const JointTorques tiltTau = GravityComp::estimateLegTorques(pose[0], baseCfg, 0U, 1.0f / 3.0f, 0.25f, 0.20f);
  expectTrue(std::fabs(flatTau.coxaNm) < 1.0e-4f, "Zero coxa holding torque on flat level chassis");
  expectTrue(std::fabs(tiltTau.coxaNm) > 0.01f, "Tilted chassis excites non-zero coxa gravity torque");

  // 3. Feedforward offset bounds check.
  const float ffClamped = GravityComp::torqueToFeedforwardRad(100.0f, 10.0f, 0.14f);
  expectTrue(std::fabs(ffClamped - 0.14f) < 1.0e-6f, "Feedforward compensation respects max clamp");
  const float ffZero = GravityComp::torqueToFeedforwardRad(1.0f, 0.0f, 0.14f);
  expectTrue(ffZero == 0.0f, "Zero stiffness input returns safe zero compensation");

  // 4. PowerBudget brownout risk classification & startup batching.
  HexapodConfig sagCfg = makeDefaultHexapodConfig(GravityPreset::Earth);
  sagCfg.bodyMassKg = 4.5f;
  sagCfg.power.sourceInternalResistanceOhm = 0.25f;
  sagCfg.power.nominalBusVoltageV = 5.4f;
  sagCfg.power.brownoutCutoffVoltageV = 4.95f;
  const GravityCompResult heavyGrav = GravityComp::estimateHexapodTorques(pose, tripodStance, sagCfg);
  const PowerBudgetReport sagReport = PowerBudget::evaluate(heavyGrav, sagCfg.power);
  expectTrue(sagReport.risk == BrownoutRiskLevel::Critical || sagReport.risk == BrownoutRiskLevel::Warning,
             "High-load high-resistance rail triggers BrownoutRisk");
  expectTrue(sagReport.recommendedTorqueScale < 1.0f, "Recommended torque scale drops under overload");

  const uint8_t batch = PowerBudget::recommendStartupBatchSize(1.5f, 5.0f);
  expectTrue(batch == 3U, "Startup batch recommends floor(5.0 / 1.5) == 3 servos");

  std::printf("test_gravity_and_power: Earth I=%.2fA vs Moon I=%.2fA, failures=%d\n",
              static_cast<double>(earthTotalCurrent),
              static_cast<double>(moonTotalCurrent),
              gFailures);
  return gFailures == 0 ? 0 : 1;
}
