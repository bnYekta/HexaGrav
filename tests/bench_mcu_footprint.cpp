// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <chrono>
#include <cstdio>
#include <hexagrav/HexaGrav.hpp>

using namespace hexagrav;

int main() {
  const HexapodConfig cfg = makeDefaultHexapodConfig(GravityPreset::Earth);

  std::printf("=== HexaGrav Deterministic Memory & Latency Benchmark ===\n\n");
  std::printf("Struct Footprint (bytes):\n");
  std::printf("  sizeof(Vec3)                      = %zu B\n", sizeof(Vec3));
  std::printf("  sizeof(JointAngles)               = %zu B\n", sizeof(JointAngles));
  std::printf("  sizeof(JointTorques)              = %zu B\n", sizeof(JointTorques));
  std::printf("  sizeof(HexapodConfig)             = %zu B\n", sizeof(HexapodConfig));
  std::printf("  sizeof(FkResult)                  = %zu B\n", sizeof(FkResult));
  std::printf("  sizeof(IkResult)                  = %zu B\n", sizeof(IkResult));
  std::printf("  sizeof(GravityCompResult)         = %zu B\n", sizeof(GravityCompResult));
  std::printf("  sizeof(HexapodFootTargets)        = %zu B\n", sizeof(HexapodFootTargets));
  std::printf("  sizeof(PowerBudgetReport)         = %zu B\n", sizeof(PowerBudgetReport));
  std::printf("  sizeof(GaitEngine)                = %zu B\n", sizeof(GaitEngine));
  std::printf("  sizeof(SafetyGuard)               = %zu B\n", sizeof(SafetyGuard));
  std::printf("  sizeof(Continuous360ServoMapper)  = %zu B\n", sizeof(Continuous360ServoMapper));

  GaitEngine gait;
  SafetyGuard guard;
  GaitCommand cmd;
  cmd.gait = GaitType::Tripod;
  cmd.vxNormalized = 0.7f;
  cmd.vyNormalized = 0.1f;
  cmd.wzNormalized = 0.2f;

  JointAngles initPose[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    initPose[i] = JointAngles(0.0f, 0.25f, -1.4f);
  }
  guard.reset(initPose);

  constexpr int kIterations = 50000;
  volatile float sink = 0.0f;

  // Benchmark 1: Full 18-DOF pipeline tick (Gait + 6x IK + GravityComp + PowerBudget + SafetyGuard).
  const auto tStartFull = std::chrono::steady_clock::now();
  for (int it = 0; it < kIterations; ++it) {
    const HexapodFootTargets feet = gait.update(cmd, cfg, 0.01f);
    JointAngles ikPose[kNumLegs];
    for (uint8_t l = 0U; l < kNumLegs; ++l) {
      ikPose[l] = Kinematics::inverseKinematicsBody(feet.footBody[l], cfg.legGeometry, cfg.legMounts[l]).angles;
    }
    const GravityCompResult grav =
        GravityComp::estimateHexapodTorques(ikPose, feet.inStance, cfg, 0.02f, -0.01f);
    const PowerBudgetReport pwr = PowerBudget::evaluate(grav, cfg.power);
    JointAngles safeOut[kNumLegs];
    guard.enforce(ikPose, cfg, 0.01f, &pwr, safeOut);
    sink += safeOut[0].femurRad + pwr.totalCurrentA;
  }
  const auto tEndFull = std::chrono::steady_clock::now();
  const double fullNs =
      static_cast<double>(
          std::chrono::duration_cast<std::chrono::nanoseconds>(tEndFull - tStartFull).count()) /
      static_cast<double>(kIterations);

  // Benchmark 2: Single-leg IK + Jacobian isolated throughput.
  const auto tStartIk = std::chrono::steady_clock::now();
  for (int it = 0; it < kIterations * 4; ++it) {
    const float off = static_cast<float>(it & 63) * 0.0005f;
    const IkResult ik = Kinematics::inverseKinematicsLocal(Vec3(0.14f + off, 0.02f, -0.10f), cfg.legGeometry);
    Mat3 j{};
    Kinematics::computeJacobianLocal(ik.angles, cfg.legGeometry, &j);
    sink += ik.angles.tibiaRad + j.m[2][1];
  }
  const auto tEndIk = std::chrono::steady_clock::now();
  const double ikNs =
      static_cast<double>(
          std::chrono::duration_cast<std::chrono::nanoseconds>(tEndIk - tStartIk).count()) /
      static_cast<double>(kIterations * 4);

  std::printf("\nMeasured Host Execution Throughput (%d full-tick iterations, non-inlined accumulator=%.2f):\n",
              kIterations, static_cast<double>(sink));
  std::printf("  Single-leg IK + 3x3 Jacobian      = %.1f ns (%.3f us)\n", ikNs, ikNs * 1.0e-3);
  std::printf("  Full 18-DOF Tripod Control Tick   = %.1f ns (%.3f us)\n", fullNs, fullNs * 1.0e-3);
  return 0;
}
