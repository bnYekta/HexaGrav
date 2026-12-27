// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_H_
#define HEXAGRAV_H_

/**
 * @file HexaGrav.h
 * @brief Arduino Library Specification v1.5+ and single-entry umbrella header for HexaGrav.
 *
 * HexaGrav is a zero-heap, hardware-agnostic C++ library for 3-DOF/18-DOF hexapod
 * kinematics, planetary gravity-compensation torque estimation, jerk-limited motion
 * profiles, multi-gait trajectory generation, power/brownout budgeting, safety guards,
 * and positional / 360-degree continuous-rotation servo adapters.
 */

#include "HexaGravTypes.h"
#include "HexaGravConfig.h"
#include "Kinematics.h"
#include "GravityComp.h"
#include "MotionProfile.h"
#include "GaitEngine.h"
#include "PowerBudget.h"
#include "SafetyGuard.h"
#include "ServoAdapter.h"

namespace hexagrav {

constexpr uint8_t kVersionMajor = 1U;
constexpr uint8_t kVersionMinor = 0U;
constexpr uint8_t kVersionPatch = 0U;

}  // namespace hexagrav

#endif  // HEXAGRAV_H_
