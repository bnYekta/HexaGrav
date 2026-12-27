// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_POWER_BUDGET_H_
#define HEXAGRAV_POWER_BUDGET_H_

#include "HexaGravConfig.h"

namespace hexagrav {

/**
 * @brief Estimates electrical current draw, voltage sag, and brownout risk from joint torques.
 *
 * Designed specifically to help microcontroller hexapod teams avoid sudden MCU/servo bus resets
 * under high Earth gravity or heavy terrain loads without requiring live current-shunt sensors.
 */
class PowerBudget {
 public:
  /**
   * @brief Estimate electrical steady-state current (A) for a single servo holding `torqueNm`.
   */
  static float estimateJointCurrentA(float torqueNm, const ActuatorPowerConfig& pcfg);

  /**
   * @brief Estimate electrical current draw (A) across one 3-DOF leg.
   */
  static float estimateLegCurrentA(const JointTorques& torques, const ActuatorPowerConfig& pcfg);

  /**
   * @brief Compute full 18-servo electrical bus report, voltage sag, and safe torque scale.
   */
  static PowerBudgetReport evaluate(const GravityCompResult& gravityResult,
                                    const ActuatorPowerConfig& pcfg);

  /**
   * @brief Recommend staggered servo startup batch size so peak surge fits safe bus current limit.
   */
  static uint8_t recommendStartupBatchSize(float expectedSurgePerServoA,
                                           float maxStartupCurrentA);
};

}  // namespace hexagrav

#endif  // HEXAGRAV_POWER_BUDGET_H_
