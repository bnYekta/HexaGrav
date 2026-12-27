// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include <cmath>
#include <cstdio>
#include <limits>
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
    std::printf("[FAIL] %s (got %.6f expected %.6f tol %.6f)\n", msg,
                static_cast<double>(a), static_cast<double>(b), static_cast<double>(tol));
    ++gFailures;
  }
}

}  // namespace

int main() {
  const HexapodConfig cfg = makeDefaultHexapodConfig(GravityPreset::Earth);
  const LegGeometryConfig& geom = cfg.legGeometry;

  // 1. Exhaustive FK -> IK -> FK round-trip across reachable joint configurations.
  uint32_t testedPoints = 0U;
  for (int ic = -3; ic <= 3; ++ic) {
    for (int ife = -2; ife <= 3; ++ife) {
      for (int it = -4; it <= -1; ++it) {
        const float q0 = static_cast<float>(ic) * 0.22f;
        const float q1 = static_cast<float>(ife) * 0.25f;
        const float q2 = static_cast<float>(it) * 0.48f;
        const JointAngles inputAngles(q0, q1, q2);

        const FkResult fk1 = Kinematics::forwardKinematics(inputAngles, geom, cfg.legMounts[0]);
        expectTrue(fk1.status == Status::Ok, "FK succeeded on valid joint angles");

        const IkResult ik = Kinematics::inverseKinematicsBody(fk1.footBody, geom, cfg.legMounts[0]);
        expectTrue(!ik.workspaceClamped && !ik.jointLimitClamped,
                   "Valid joint configuration was not unexpectedly clamped");

        const FkResult fk2 = Kinematics::forwardKinematics(ik.angles, geom, cfg.legMounts[0]);
        expectNear(fk1.footBody.x, fk2.footBody.x, 2.0e-4f, "Round-trip footBody.x matches");
        expectNear(fk1.footBody.y, fk2.footBody.y, 2.0e-4f, "Round-trip footBody.y matches");
        expectNear(fk1.footBody.z, fk2.footBody.z, 2.0e-4f, "Round-trip footBody.z matches");
        ++testedPoints;
      }
    }
  }
  expectTrue(testedPoints > 100U, "Tested full multi-axis reachable grid");

  // 2. Analytical Jacobian check against central finite differences.
  const JointAngles jacPose(0.24f, 0.35f, -1.55f);
  Mat3 jAnalytic{};
  expectTrue(Kinematics::computeJacobianLocal(jacPose, geom, &jAnalytic) == Status::Ok,
             "computeJacobianLocal returned Ok");
  const float eps = 1.0e-4f;
  for (int col = 0; col < 3; ++col) {
    JointAngles plus = jacPose;
    JointAngles minus = jacPose;
    if (col == 0) {
      plus.coxaRad += eps;
      minus.coxaRad -= eps;
    } else if (col == 1) {
      plus.femurRad += eps;
      minus.femurRad -= eps;
    } else {
      plus.tibiaRad += eps;
      minus.tibiaRad -= eps;
    }
    const FkResult fPlus = Kinematics::forwardKinematics(plus, geom, cfg.legMounts[0]);
    const FkResult fMinus = Kinematics::forwardKinematics(minus, geom, cfg.legMounts[0]);
    const float fdX = (fPlus.footLocal.x - fMinus.footLocal.x) / (2.0f * eps);
    const float fdY = (fPlus.footLocal.y - fMinus.footLocal.y) / (2.0f * eps);
    const float fdZ = (fPlus.footLocal.z - fMinus.footLocal.z) / (2.0f * eps);
    expectNear(jAnalytic.m[0][col], fdX, 2.0e-3f, "Jacobian row 0 matches FD");
    expectNear(jAnalytic.m[1][col], fdY, 2.0e-3f, "Jacobian row 1 matches FD");
    expectNear(jAnalytic.m[2][col], fdZ, 2.0e-3f, "Jacobian row 2 matches FD");
  }

  // 3. Out-of-reach targets must clamp cleanly with zero NaN/Inf.
  const IkResult farTarget = Kinematics::inverseKinematicsLocal(Vec3(3.5f, 1.5f, -2.0f), geom);
  expectTrue(farTarget.workspaceClamped, "Far out-of-reach target sets workspaceClamped");
  expectTrue(isFiniteFloat(farTarget.angles.coxaRad) &&
                 isFiniteFloat(farTarget.angles.femurRad) &&
                 isFiniteFloat(farTarget.angles.tibiaRad),
             "Clamped far target angles remain finite");

  const IkResult nearOrigin = Kinematics::inverseKinematicsLocal(Vec3(0.0f, 0.0f, 0.0f), geom);
  expectTrue(nearOrigin.workspaceClamped, "Origin target sets workspaceClamped");
  expectTrue(isFiniteFloat(nearOrigin.angles.coxaRad) &&
                 isFiniteFloat(nearOrigin.angles.femurRad) &&
                 isFiniteFloat(nearOrigin.angles.tibiaRad),
             "Origin target angles remain finite");

  // 4. Singularity metric drops near full knee extension (q2 -> 0) and peaks mid-flexion.
  const float manipMid = Kinematics::manipulabilityIndex(JointAngles(0.0f, 0.25f, -1.57f), geom);
  const float manipFlat = Kinematics::manipulabilityIndex(JointAngles(0.0f, 0.25f, -0.02f), geom);
  expectTrue(manipMid > manipFlat * 10.0f, "Manipulability clearly detects knee extension singularity");

  // 5. NaN & Inf firewall inside Kinematics.
  const float qNan = std::numeric_limits<float>::quiet_NaN();
  const float qInf = std::numeric_limits<float>::infinity();
  const IkResult nanRes = Kinematics::inverseKinematicsLocal(Vec3(qNan, 0.0f, -0.1f), geom);
  expectTrue(nanRes.status == Status::NonFiniteInput, "NaN local target rejected with NonFiniteInput");
  expectTrue(isFiniteFloat(nanRes.angles.femurRad), "NaN rejection leaves zero-safe angles");

  const IkResult infRes = Kinematics::inverseKinematicsBody(Vec3(0.1f, qInf, -0.1f), geom, cfg.legMounts[0]);
  expectTrue(infRes.status == Status::NonFiniteInput, "Inf body target rejected with NonFiniteInput");

  std::printf("test_kinematics: %u points verified, failures=%d\n", testedPoints, gFailures);
  return gFailures == 0 ? 0 : 1;
}
