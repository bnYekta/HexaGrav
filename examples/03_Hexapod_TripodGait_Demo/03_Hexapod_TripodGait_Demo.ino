// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <HexaGrav.h>

using namespace hexagrav;

namespace {

Status serialLogServoDriver(uint8_t legIndex,
                            uint8_t jointIndex,
                            float targetAngleRad,
                            float torqueFeedforwardNm,
                            float estimatedCurrentA,
                            void* userContext) {
  PositionalServoMapper::OutputCommand cmd = PositionalServoMapper::mapAngle(
      targetAngleRad, torqueFeedforwardNm, PositionalServoConfig());
  (void)userContext;
  if (legIndex == 0U && jointIndex == 1U) {
    Serial.print(F("L0 Femur us="));
    Serial.print(cmd.pulseUs, 1);
    Serial.print(F(" I_est="));
    Serial.println(estimatedCurrentA, 3);
  }
  return Status::Ok;
}

HexapodConfig gConfig;
GaitEngine gGait;
SafetyGuard gSafety;
CallbackServoAdapter gDriver(serialLogServoDriver, nullptr);
unsigned long gLastMicros = 0UL;

}  // namespace

void setup() {
  Serial.begin(115200);
  gConfig = makeDefaultHexapodConfig(GravityPreset::Earth);

  GaitCommand standCmd{};
  standCmd.gait = GaitType::Stand;
  const HexapodFootTargets feet = gGait.update(standCmd, gConfig, 0.02f);

  JointAngles initPose[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    initPose[i] =
        Kinematics::inverseKinematicsBody(feet.footBody[i], gConfig.legGeometry, gConfig.legMounts[i])
            .angles;
  }
  gSafety.reset(initPose);
  gLastMicros = micros();
}

void loop() {
  const unsigned long nowUs = micros();
  const float dt = static_cast<float>(nowUs - gLastMicros) * 1.0e-6f;
  if (dt < 0.02f) {
    return;
  }
  gLastMicros = nowUs;

  GaitCommand cmd{};
  cmd.gait = GaitType::Tripod;
  cmd.vxNormalized = 0.65f;
  cmd.vyNormalized = 0.0f;
  cmd.wzNormalized = 0.0f;

  const HexapodFootTargets feet = gGait.update(cmd, gConfig, dt);

  JointAngles ikAngles[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    ikAngles[i] =
        Kinematics::inverseKinematicsBody(feet.footBody[i], gConfig.legGeometry, gConfig.legMounts[i])
            .angles;
  }

  const GravityCompResult grav =
      GravityComp::estimateHexapodTorques(ikAngles, feet.inStance, gConfig);
  const PowerBudgetReport pwr = PowerBudget::evaluate(grav, gConfig.power);

  JointAngles safeAngles[kNumLegs];
  gSafety.enforce(ikAngles, gConfig, dt, &pwr, safeAngles);

  for (uint8_t leg = 0U; leg < kNumLegs; ++leg) {
    const float iCoxa = PowerBudget::estimateJointCurrentA(grav.torques[leg].coxaNm, gConfig.power);
    const float iFemur = PowerBudget::estimateJointCurrentA(grav.torques[leg].femurNm, gConfig.power);
    const float iTibia = PowerBudget::estimateJointCurrentA(grav.torques[leg].tibiaNm, gConfig.power);
    gDriver.writeJoint(leg, 0U, safeAngles[leg].coxaRad, grav.torques[leg].coxaNm, iCoxa);
    gDriver.writeJoint(leg, 1U, safeAngles[leg].femurRad, grav.torques[leg].femurNm, iFemur);
    gDriver.writeJoint(leg, 2U, safeAngles[leg].tibiaRad, grav.torques[leg].tibiaNm, iTibia);
  }
}
