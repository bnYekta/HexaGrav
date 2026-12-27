// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include "PowerBudget.h"

namespace hexagrav {

float PowerBudget::estimateJointCurrentA(float torqueNm, const ActuatorPowerConfig& pcfg) {
  if (!isFiniteFloat(torqueNm) || !isFiniteFloat(pcfg.torqueConstantNmPerA) ||
      !isFiniteFloat(pcfg.gearEfficiency) || !isFiniteFloat(pcfg.noLoadCurrentPerServoA)) {
    return 0.0f;
  }

  const float kt = (pcfg.torqueConstantNmPerA > 1.0e-4f) ? pcfg.torqueConstantNmPerA : 1.0e-4f;
  const float eff = clampFloat(pcfg.gearEfficiency, 0.05f, 1.0f);
  const float friction = (isFiniteFloat(pcfg.staticFrictionTorqueNm) &&
                          pcfg.staticFrictionTorqueNm >= 0.0f)
                             ? pcfg.staticFrictionTorqueNm
                             : 0.0f;
  const float noLoad = (pcfg.noLoadCurrentPerServoA >= 0.0f) ? pcfg.noLoadCurrentPerServoA : 0.0f;
  const float loadTorque = hgFabs(torqueNm);

  // Motor current tracks mechanical torque demand plus gearbox Coulomb/gear-mesh friction.
  return noLoad + (loadTorque + friction) / (kt * eff);
}

float PowerBudget::estimateLegCurrentA(const JointTorques& torques,
                                       const ActuatorPowerConfig& pcfg) {
  return estimateJointCurrentA(torques.coxaNm, pcfg) +
         estimateJointCurrentA(torques.femurNm, pcfg) +
         estimateJointCurrentA(torques.tibiaNm, pcfg);
}

PowerBudgetReport PowerBudget::evaluate(const GravityCompResult& gravityResult,
                                        const ActuatorPowerConfig& pcfg) {
  PowerBudgetReport report{};
  if (gravityResult.status == Status::NonFiniteInput ||
      gravityResult.status == Status::InvalidConfig ||
      !isFiniteFloat(pcfg.nominalBusVoltageV) || pcfg.nominalBusVoltageV <= 0.1f) {
    report.status = Status::InvalidConfig;
    report.risk = BrownoutRiskLevel::Critical;
    report.recommendedTorqueScale = 0.0f;
    return report;
  }

  float totalI = 0.0f;
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    const float legI = estimateLegCurrentA(gravityResult.torques[i], pcfg);
    report.legCurrentA[i] = legI;
    totalI += legI;
  }

  const float rInt = (isFiniteFloat(pcfg.sourceInternalResistanceOhm) &&
                      pcfg.sourceInternalResistanceOhm >= 0.0f)
                         ? pcfg.sourceInternalResistanceOhm
                         : 0.0f;
  const float vBus = pcfg.nominalBusVoltageV - totalI * rInt;
  const float cutoff = isFiniteFloat(pcfg.brownoutCutoffVoltageV) ? pcfg.brownoutCutoffVoltageV : 4.8f;
  const float margin = vBus - cutoff;
  const float maxCont = (isFiniteFloat(pcfg.maxContinuousTotalCurrentA) &&
                         pcfg.maxContinuousTotalCurrentA > 0.1f)
                            ? pcfg.maxContinuousTotalCurrentA
                            : 10.0f;

  report.totalCurrentA = totalI;
  report.estimatedBusVoltageV = vBus;
  report.voltageMarginV = margin;

  if (margin <= 0.0f || totalI > maxCont * 1.25f) {
    report.risk = BrownoutRiskLevel::Critical;
    report.status = Status::BrownoutRisk;
  } else if (margin < 0.35f || totalI > maxCont) {
    report.risk = BrownoutRiskLevel::Warning;
    report.status = Status::BrownoutRisk;
  } else if (totalI > 0.75f * maxCont) {
    report.risk = BrownoutRiskLevel::Elevated;
    report.status = Status::Ok;
  } else {
    report.risk = BrownoutRiskLevel::Nominal;
    report.status = Status::Ok;
  }

  float currentCap = maxCont;
  if (rInt > 1.0e-4f) {
    const float vAllowedDrop = pcfg.nominalBusVoltageV - (cutoff + 0.35f);
    const float voltageSafeCurrent =
        (vAllowedDrop > 0.1f) ? (vAllowedDrop / rInt) : (0.15f * totalI);
    if (voltageSafeCurrent < currentCap) {
      currentCap = voltageSafeCurrent;
    }
  }

  if (totalI > currentCap && totalI > 1.0e-4f) {
    report.recommendedTorqueScale = clampFloat(currentCap / totalI, 0.15f, 1.0f);
  } else {
    report.recommendedTorqueScale = 1.0f;
  }

  return report;
}

uint8_t PowerBudget::recommendStartupBatchSize(float expectedSurgePerServoA,
                                               float maxStartupCurrentA) {
  if (!isFiniteFloat(expectedSurgePerServoA) || !isFiniteFloat(maxStartupCurrentA) ||
      expectedSurgePerServoA <= 1.0e-3f || maxStartupCurrentA <= 1.0e-3f) {
    return 1U;
  }
  const float raw = hgFloor(maxStartupCurrentA / expectedSurgePerServoA);
  const float bounded = clampFloat(raw, 1.0f, static_cast<float>(kTotalJoints));
  return static_cast<uint8_t>(bounded);
}

}  // namespace hexagrav
