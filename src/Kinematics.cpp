// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include "Kinematics.h"

namespace hexagrav {

namespace {

constexpr float kMinEpsilonM = 1.0e-5f;

}  // namespace

bool Kinematics::isValidGeometry(const LegGeometryConfig& geom) {
  if (!isFiniteFloat(geom.coxaLengthM) || !isFiniteFloat(geom.femurLengthM) ||
      !isFiniteFloat(geom.tibiaLengthM) || !isFiniteFloat(geom.reachSafetyMarginM)) {
    return false;
  }
  if (geom.coxaLengthM < 0.0f || geom.femurLengthM <= kMinEpsilonM ||
      geom.tibiaLengthM <= kMinEpsilonM || geom.reachSafetyMarginM < 0.0f) {
    return false;
  }
  return (geom.coxaMinRad <= geom.coxaMaxRad) && (geom.femurMinRad <= geom.femurMaxRad) &&
         (geom.tibiaMinRad <= geom.tibiaMaxRad);
}

Vec3 Kinematics::bodyToLegLocal(const Vec3& footBody, const LegMountConfig& mount) {
  const float dx = footBody.x - mount.mountPosM.x;
  const float dy = footBody.y - mount.mountPosM.y;
  const float dz = footBody.z - mount.mountPosM.z;
  const float cy = hgCos(mount.mountYawRad);
  const float sy = hgSin(mount.mountYawRad);
  return Vec3(dx * cy + dy * sy, -dx * sy + dy * cy, dz);
}

Vec3 Kinematics::legLocalToBody(const Vec3& footLocal, const LegMountConfig& mount) {
  const float cy = hgCos(mount.mountYawRad);
  const float sy = hgSin(mount.mountYawRad);
  return Vec3(mount.mountPosM.x + footLocal.x * cy - footLocal.y * sy,
              mount.mountPosM.y + footLocal.x * sy + footLocal.y * cy,
              mount.mountPosM.z + footLocal.z);
}

FkResult Kinematics::forwardKinematics(const JointAngles& angles,
                                       const LegGeometryConfig& geom,
                                       const LegMountConfig& mount) {
  FkResult result{};
  if (!isValidGeometry(geom) || !isFiniteFloat(angles.coxaRad) ||
      !isFiniteFloat(angles.femurRad) || !isFiniteFloat(angles.tibiaRad)) {
    result.status = Status::NonFiniteInput;
    return result;
  }

  const float c0 = hgCos(angles.coxaRad);
  const float s0 = hgSin(angles.coxaRad);
  const float c1 = hgCos(angles.femurRad);
  const float s1 = hgSin(angles.femurRad);
  const float q12 = angles.femurRad + angles.tibiaRad;
  const float c12 = hgCos(q12);
  const float s12 = hgSin(q12);

  const float rCoxa = geom.coxaLengthM;
  const float rFemur = rCoxa + geom.femurLengthM * c1;
  const float zFemur = geom.femurLengthM * s1;
  const float rFoot = rFemur + geom.tibiaLengthM * c12;
  const float zFoot = zFemur + geom.tibiaLengthM * s12;

  result.coxaTipLocal = Vec3(rCoxa * c0, rCoxa * s0, 0.0f);
  result.femurTipLocal = Vec3(rFemur * c0, rFemur * s0, zFemur);
  result.footLocal = Vec3(rFoot * c0, rFoot * s0, zFoot);
  result.footBody = legLocalToBody(result.footLocal, mount);
  result.status = Status::Ok;
  return result;
}

JointAngles Kinematics::clampToLimits(const JointAngles& raw,
                                      const LegGeometryConfig& geom,
                                      bool* outWasClamped) {
  const float c = clampFloat(raw.coxaRad, geom.coxaMinRad, geom.coxaMaxRad);
  const float f = clampFloat(raw.femurRad, geom.femurMinRad, geom.femurMaxRad);
  const float t = clampFloat(raw.tibiaRad, geom.tibiaMinRad, geom.tibiaMaxRad);
  if (outWasClamped != nullptr) {
    *outWasClamped = (c != raw.coxaRad) || (f != raw.femurRad) || (t != raw.tibiaRad);
  }
  return JointAngles(c, f, t);
}

IkResult Kinematics::inverseKinematicsLocal(const Vec3& footLocal,
                                            const LegGeometryConfig& geom) {
  IkResult result{};
  if (!isValidGeometry(geom) || !isFiniteVec3(footLocal)) {
    result.status = isValidGeometry(geom) ? Status::NonFiniteInput : Status::InvalidConfig;
    return result;
  }

  const float rHoriz = hgSqrt(footLocal.x * footLocal.x + footLocal.y * footLocal.y);
  result.radialReachM = rHoriz;

  float q0 = 0.0f;
  if (rHoriz > kMinEpsilonM) {
    q0 = hgAtan2(footLocal.y, footLocal.x);
  }

  const float l1 = geom.coxaLengthM;
  const float l2 = geom.femurLengthM;
  const float l3 = geom.tibiaLengthM;

  const float lForward = rHoriz - l1;
  float dRaw = hgSqrt(lForward * lForward + footLocal.z * footLocal.z);

  const float margin = clampFloat(geom.reachSafetyMarginM, 1.0e-4f, 0.25f * (l2 + l3));
  const float minReach = hgFabs(l2 - l3) + margin;
  const float maxReach = (l2 + l3) - margin;
  const float lowerBound = (minReach < maxReach) ? minReach : (0.5f * (l2 + l3));
  const float upperBound = (maxReach > lowerBound) ? maxReach : (lowerBound + kMinEpsilonM);

  bool wsClamped = false;
  float d = dRaw;
  if (d < lowerBound) {
    d = lowerBound;
    wsClamped = true;
  } else if (d > upperBound) {
    d = upperBound;
    wsClamped = true;
  }

  // Re-project (lForward, z) onto sphere of radius d while keeping direction well-defined.
  float lEff = lForward;
  float zEff = footLocal.z;
  if (wsClamped) {
    if (dRaw > kMinEpsilonM) {
      const float scale = d / dRaw;
      lEff = lForward * scale;
      zEff = footLocal.z * scale;
    } else {
      lEff = d;
      zEff = 0.0f;
    }
  }

  const float denomKnee = 2.0f * l2 * l3;
  const float cosKnee = (l2 * l2 + l3 * l3 - d * d) / denomKnee;
  const float q2 = safeAcos(cosKnee) - kPi;  // Elbow-up knee flexion [-pi, 0].

  const float beta1 = hgAtan2(zEff, lEff);
  const float denomFemur = 2.0f * l2 * d;
  const float cosBeta2 = (l2 * l2 + d * d - l3 * l3) / denomFemur;
  const float beta2 = safeAcos(cosBeta2);
  const float q1 = beta1 + beta2;

  const JointAngles rawAngles(q0, q1, q2);
  bool jlClamped = false;
  result.angles = clampToLimits(rawAngles, geom, &jlClamped);
  result.workspaceClamped = wsClamped;
  result.jointLimitClamped = jlClamped;
  result.manipulability = manipulabilityIndex(result.angles, geom);

  if (wsClamped || jlClamped) {
    result.status = Status::TargetClamped;
  } else if (result.manipulability < 1.0e-5f) {
    result.status = Status::SingularityNear;
  } else {
    result.status = Status::Ok;
  }
  return result;
}

IkResult Kinematics::inverseKinematicsBody(const Vec3& footBody,
                                           const LegGeometryConfig& geom,
                                           const LegMountConfig& mount) {
  if (!isValidGeometry(geom) || !isFiniteVec3(footBody) ||
      !isFiniteVec3(mount.mountPosM) || !isFiniteFloat(mount.mountYawRad)) {
    IkResult invalid{};
    invalid.status = Status::NonFiniteInput;
    return invalid;
  }
  const Vec3 localTarget = bodyToLegLocal(footBody, mount);
  return inverseKinematicsLocal(localTarget, geom);
}

Status Kinematics::computeJacobianLocal(const JointAngles& angles,
                                        const LegGeometryConfig& geom,
                                        Mat3* outJacobian) {
  if (outJacobian == nullptr) {
    return Status::InvalidConfig;
  }
  if (!isValidGeometry(geom) || !isFiniteFloat(angles.coxaRad) ||
      !isFiniteFloat(angles.femurRad) || !isFiniteFloat(angles.tibiaRad)) {
    return Status::NonFiniteInput;
  }

  const float c0 = hgCos(angles.coxaRad);
  const float s0 = hgSin(angles.coxaRad);
  const float c1 = hgCos(angles.femurRad);
  const float s1 = hgSin(angles.femurRad);
  const float q12 = angles.femurRad + angles.tibiaRad;
  const float c12 = hgCos(q12);
  const float s12 = hgSin(q12);

  const float r = geom.coxaLengthM + geom.femurLengthM * c1 + geom.tibiaLengthM * c12;
  const float drDq1 = -(geom.femurLengthM * s1 + geom.tibiaLengthM * s12);
  const float drDq2 = -(geom.tibiaLengthM * s12);
  const float dzDq1 = geom.femurLengthM * c1 + geom.tibiaLengthM * c12;
  const float dzDq2 = geom.tibiaLengthM * c12;

  outJacobian->m[0][0] = -r * s0;
  outJacobian->m[0][1] = drDq1 * c0;
  outJacobian->m[0][2] = drDq2 * c0;

  outJacobian->m[1][0] = r * c0;
  outJacobian->m[1][1] = drDq1 * s0;
  outJacobian->m[1][2] = drDq2 * s0;

  outJacobian->m[2][0] = 0.0f;
  outJacobian->m[2][1] = dzDq1;
  outJacobian->m[2][2] = dzDq2;

  return Status::Ok;
}

float Kinematics::manipulabilityIndex(const JointAngles& angles,
                                      const LegGeometryConfig& geom) {
  if (!isValidGeometry(geom) || !isFiniteFloat(angles.femurRad) ||
      !isFiniteFloat(angles.tibiaRad)) {
    return 0.0f;
  }
  const float r = geom.coxaLengthM + geom.femurLengthM * hgCos(angles.femurRad) +
                  geom.tibiaLengthM * hgCos(angles.femurRad + angles.tibiaRad);
  const float det = r * geom.femurLengthM * geom.tibiaLengthM * hgSin(angles.tibiaRad);
  return hgFabs(det);
}

}  // namespace hexagrav
