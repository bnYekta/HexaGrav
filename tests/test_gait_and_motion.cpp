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

void expectNear(float a, float b, float tol, const char* msg) {
  if (!std::isfinite(a) || !std::isfinite(b) || std::fabs(a - b) > tol) {
    std::printf("[FAIL] %s (got %.6f expected %.6f)\n", msg,
                static_cast<double>(a), static_cast<double>(b));
    ++gFailures;
  }
}

}  // namespace

int main() {
  const HexapodConfig cfg = makeDefaultHexapodConfig(GravityPreset::Mars);

  // 1. Cubic, quintic & swing arch boundary invariants.
  expectNear(MotionProfile::cubicEase(0.0f), 0.0f, 1.0e-6f, "cubicEase(0)==0");
  expectNear(MotionProfile::cubicEase(1.0f), 1.0f, 1.0e-6f, "cubicEase(1)==1");
  expectNear(MotionProfile::quinticEase(0.0f), 0.0f, 1.0e-6f, "quinticEase(0)==0");
  expectNear(MotionProfile::quinticEase(0.5f), 0.5f, 1.0e-6f, "quinticEase(0.5)==0.5");
  expectNear(MotionProfile::quinticEase(1.0f), 1.0f, 1.0e-6f, "quinticEase(1)==1");
  expectNear(MotionProfile::softSwingArch(0.0f), 0.0f, 1.0e-6f, "softSwingArch(0)==0");
  expectNear(MotionProfile::softSwingArch(0.5f), 1.0f, 1.0e-6f, "softSwingArch(0.5)==1");
  expectNear(MotionProfile::softSwingArch(1.0f), 0.0f, 1.0e-5f, "softSwingArch(1)==0");

  // Strict monotonicity on quinticEase.
  float prevQ = -1.0f;
  for (int i = 0; i <= 50; ++i) {
    const float q = MotionProfile::quinticEase(static_cast<float>(i) / 50.0f);
    expectTrue(q >= prevQ, "quinticEase monotonically non-decreasing");
    prevQ = q;
  }

  // 2. MotionSmoother1D converges without overshoot.
  MotionSmoother1D smoother;
  smoother.reset(0.0f);
  for (int stepIdx = 0; stepIdx < 120; ++stepIdx) {
    const float val = smoother.step(1.0f, 2.5f, 12.0f, 0.01f);
    expectTrue(val >= -1.0e-5f && val <= 1.0001f, "Smoother never overshoots step target");
  }
  expectNear(smoother.position(), 1.0f, 5.0e-3f, "Smoother reaches target smoothly");

  // 3. LowPassFilter converges to steady step value.
  LowPassFilter lpf;
  lpf.reset(0.0f);
  for (int k = 0; k < 200; ++k) {
    lpf.update(3.0f, 4.0f, 0.01f);
  }
  expectNear(lpf.value(), 3.0f, 1.0e-2f, "LPF converges to constant reference");

  // 4. GaitEngine duty factor and static stillness invariants across Tripod/Wave/Ripple.
  GaitEngine gait;
  GaitCommand idleCmd{};
  idleCmd.gait = GaitType::Tripod;
  idleCmd.vxNormalized = 0.0f;
  idleCmd.vyNormalized = 0.0f;
  idleCmd.wzNormalized = 0.0f;

  const HexapodFootTargets f0 = gait.update(idleCmd, cfg, 0.02f);
  const HexapodFootTargets f1 = gait.update(idleCmd, cfg, 0.02f);
  expectTrue(f0.stanceCount == 6U && f1.stanceCount == 6U, "Idle command puts all 6 legs in stance");
  for (uint8_t leg = 0U; leg < kNumLegs; ++leg) {
    expectNear(f0.footBody[leg].x, f1.footBody[leg].x, 1.0e-6f, "Idle foot X has zero drift");
    expectNear(f0.footBody[leg].y, f1.footBody[leg].y, 1.0e-6f, "Idle foot Y has zero drift");
    expectNear(f0.footBody[leg].z, f1.footBody[leg].z, 1.0e-6f, "Idle foot Z has zero drift");
  }

  // Verify stance counts and trajectory continuity over full cycle for Tripod/Wave/Ripple.
  const GaitType gaits[3] = {GaitType::Tripod, GaitType::Wave, GaitType::Ripple};
  for (int g = 0; g < 3; ++g) {
    gait.reset();
    GaitCommand walkCmd{};
    walkCmd.gait = gaits[g];
    walkCmd.vxNormalized = 0.8f;
    HexapodFootTargets prevTargets{};
    bool hasPrev = false;

    for (int stepIdx = 0; stepIdx < 100; ++stepIdx) {
      const HexapodFootTargets curr = gait.update(walkCmd, cfg, 0.01f);
      if (gaits[g] == GaitType::Tripod) {
        expectTrue(curr.stanceCount == 3U, "Tripod maintains 3 legs in stance");
      } else if (gaits[g] == GaitType::Wave) {
        expectTrue(curr.stanceCount >= 5U, "Wave maintains at least 5 legs in stance");
      } else if (gaits[g] == GaitType::Ripple) {
        expectTrue(curr.stanceCount >= 4U, "Ripple maintains at least 4 legs in stance");
      }
      for (uint8_t l = 0U; l < kNumLegs; ++l) {
        expectTrue(isFiniteVec3(curr.footBody[l]), "All gait foot targets finite");
        if (hasPrev) {
          const float dx = curr.footBody[l].x - prevTargets.footBody[l].x;
          const float dy = curr.footBody[l].y - prevTargets.footBody[l].y;
          const float dz = curr.footBody[l].z - prevTargets.footBody[l].z;
          const float jump = std::sqrt(dx * dx + dy * dy + dz * dz);
          expectTrue(jump < 0.025f, "Foot target per-tick delta bounded without discontinuities");
        }
      }
      prevTargets = curr;
      hasPrev = true;
    }
  }

  std::printf("test_gait_and_motion: failures=%d\n", gFailures);
  return gFailures == 0 ? 0 : 1;
}
