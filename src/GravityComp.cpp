// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#include "GravityComp.h"

namespace hexagrav {

Vec3 GravityComp::computeBodyGravityVector(float gravityMps2,
                                           float bodyPitchRad,
                                           float bodyRollRad) {
  if (!isFiniteFloat(gravityMps2) || !isFiniteFloat(bodyPitchRad) ||
      !isFiniteFloat(bodyRollRad) || gravityMps2 < 0.0f) {
    return Vec3(0.0f, 0.0f, -9.80665f);
  }
  const float cr = hgCos(bodyRollRad);
  const float sr = hgSin(bodyRollRad);
  const float cp = hgCos(bodyPitchRad);
  const float sp = hgSin(bodyPitchRad);
  // World gravity vector is [0, 0, -g].
  // Expressing in body frame via R_x(-roll) * R_y(-pitch) * [0, 0, -g]:
  return Vec3(-gravityMps2 * sp, gravityMps2 * cp * sr, -gravityMps2 * cp * cr);
}

Vec3 GravityComp::rotateBodyVecToLegLocal(const Vec3& bodyVec, float mountYawRad) {
  const float cy = hgCos(mountYawRad);
  const float sy = hgSin(mountYawRad);
  return Vec3(bodyVec.x * cy + bodyVec.y * sy, -bodyVec.x * sy + bodyVec.y * cy, bodyVec.z);
}

JointTorques GravityComp::estimateLegTorques(const JointAngles& angles,
                                             const HexapodConfig& cfg,
                                             uint8_t legIndex,
                                             float bodyLoadShareFraction,
                                             float bodyPitchRad,
                                             float bodyRollRad) {
  if (legIndex >= kNumLegs || !Kinematics::isValidGeometry(cfg.legGeometry) ||
      !isFiniteFloat(angles.coxaRad) || !isFiniteFloat(angles.femurRad) ||
      !isFiniteFloat(angles.tibiaRad) || !isFiniteFloat(bodyLoadShareFraction)) {
    return JointTorques();
  }

  const float gMag = cfg.environment.resolveGravity();
  const Vec3 gBody = computeBodyGravityVector(gMag, bodyPitchRad, bodyRollRad);
  const Vec3 gLeg = rotateBodyVecToLegLocal(gBody, cfg.legMounts[legIndex].mountYawRad);

  const float c0 = hgCos(angles.coxaRad);
  const float s0 = hgSin(angles.coxaRad);
  const float c1 = hgCos(angles.femurRad);
  const float s1 = hgSin(angles.femurRad);
  const float q12 = angles.femurRad + angles.tibiaRad;
  const float c12 = hgCos(q12);
  const float s12 = hgSin(q12);

  const LegGeometryConfig& geom = cfg.legGeometry;
  const float lam1 = clampFloat(geom.coxaComRatio, 0.0f, 1.0f);
  const float lam2 = clampFloat(geom.femurComRatio, 0.0f, 1.0f);
  const float lam3 = clampFloat(geom.tibiaComRatio, 0.0f, 1.0f);

  // 1. Link self-weight static torques: tau_links = -sum_k J_com_k^T * (m_k * g_leg).
  // Coxa center of mass lies in z = 0 plane:
  const float r1 = lam1 * geom.coxaLengthM;
  const float tau0Coxa = -(geom.coxaMassKg * (-r1 * s0 * gLeg.x + r1 * c0 * gLeg.y));

  // Femur center of mass:
  const float r2 = geom.coxaLengthM + lam2 * geom.femurLengthM * c1;
  const float dr2Dq1 = -(lam2 * geom.femurLengthM * s1);
  const float dz2Dq1 = lam2 * geom.femurLengthM * c1;
  const float m2 = geom.femurMassKg > 0.0f ? geom.femurMassKg : 0.0f;
  const float tau0Femur = -(m2 * (-r2 * s0 * gLeg.x + r2 * c0 * gLeg.y));
  const float tau1Femur = -(m2 * (dr2Dq1 * c0 * gLeg.x + dr2Dq1 * s0 * gLeg.y + dz2Dq1 * gLeg.z));

  // Tibia center of mass:
  const float l3Com = lam3 * geom.tibiaLengthM;
  const float r3 = geom.coxaLengthM + geom.femurLengthM * c1 + l3Com * c12;
  const float dr3Dq1 = -(geom.femurLengthM * s1 + l3Com * s12);
  const float dr3Dq2 = -(l3Com * s12);
  const float dz3Dq1 = geom.femurLengthM * c1 + l3Com * c12;
  const float dz3Dq2 = l3Com * c12;
  const float m3 = geom.tibiaMassKg > 0.0f ? geom.tibiaMassKg : 0.0f;
  const float tau0Tibia = -(m3 * (-r3 * s0 * gLeg.x + r3 * c0 * gLeg.y));
  const float tau1Tibia = -(m3 * (dr3Dq1 * c0 * gLeg.x + dr3Dq1 * s0 * gLeg.y + dz3Dq1 * gLeg.z));
  const float tau2Tibia = -(m3 * (dr3Dq2 * c0 * gLeg.x + dr3Dq2 * s0 * gLeg.y + dz3Dq2 * gLeg.z));

  float tau0 = tau0Coxa + tau0Femur + tau0Tibia;
  float tau1 = tau1Femur + tau1Tibia;
  float tau2 = tau2Tibia;

  // 2. Chassis + payload gravitational load carried during stance phase: tau_body = +J_foot^T * (share * M_body * g_leg).
  const float clampedShare = clampFloat(bodyLoadShareFraction, 0.0f, 1.0f);
  if (clampedShare > 0.0f) {
    Mat3 jFoot{};
    if (Kinematics::computeJacobianLocal(angles, geom, &jFoot) == Status::Ok) {
      const float supportedMass =
          (cfg.bodyMassKg > 0.0f ? cfg.bodyMassKg : 0.0f) +
          (cfg.payloadMassKg > 0.0f ? cfg.payloadMassKg : 0.0f);
      const float fx = clampedShare * supportedMass * gLeg.x;
      const float fy = clampedShare * supportedMass * gLeg.y;
      const float fz = clampedShare * supportedMass * gLeg.z;

      tau0 += jFoot.m[0][0] * fx + jFoot.m[1][0] * fy + jFoot.m[2][0] * fz;
      tau1 += jFoot.m[0][1] * fx + jFoot.m[1][1] * fy + jFoot.m[2][1] * fz;
      tau2 += jFoot.m[0][2] * fx + jFoot.m[1][2] * fy + jFoot.m[2][2] * fz;
    }
  }

  return JointTorques(tau0, tau1, tau2);
}

GravityCompResult GravityComp::estimateHexapodTorques(const JointAngles angles[kNumLegs],
                                                      const bool inStance[kNumLegs],
                                                      const HexapodConfig& cfg,
                                                      float bodyPitchRad,
                                                      float bodyRollRad) {
  GravityCompResult out{};
  if (angles == nullptr || inStance == nullptr) {
    out.status = Status::InvalidConfig;
    return out;
  }

  uint8_t stanceCount = 0U;
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    if (inStance[i]) {
      ++stanceCount;
    }
  }

  const float share = (stanceCount > 0U) ? (1.0f / static_cast<float>(stanceCount)) : 0.0f;
  const float gMag = cfg.environment.resolveGravity();
  const float totalMass =
      (cfg.bodyMassKg > 0.0f ? cfg.bodyMassKg : 0.0f) +
      (cfg.payloadMassKg > 0.0f ? cfg.payloadMassKg : 0.0f);
  out.totalSupportVerticalForceN = (stanceCount > 0U) ? (totalMass * gMag) : 0.0f;

  float peak = 0.0f;
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    const float legShare = inStance[i] ? share : 0.0f;
    out.torques[i] =
        estimateLegTorques(angles[i], cfg, i, legShare, bodyPitchRad, bodyRollRad);
    const float absC = hgFabs(out.torques[i].coxaNm);
    const float absF = hgFabs(out.torques[i].femurNm);
    const float absT = hgFabs(out.torques[i].tibiaNm);
    if (absC > peak) peak = absC;
    if (absF > peak) peak = absF;
    if (absT > peak) peak = absT;
  }
  out.peakJointTorqueNm = peak;
  out.status = Status::Ok;
  return out;
}

float GravityComp::torqueToFeedforwardRad(float torqueNm,
                                           float servoStiffnessNmPerRad,
                                           float maxCompensationRad) {
  if (!isFiniteFloat(torqueNm) || !isFiniteFloat(servoStiffnessNmPerRad) ||
      !isFiniteFloat(maxCompensationRad) || servoStiffnessNmPerRad <= 1.0e-4f ||
      maxCompensationRad <= 0.0f) {
    return 0.0f;
  }
  const float rawRad = torqueNm / servoStiffnessNmPerRad;
  return clampFloat(rawRad, -maxCompensationRad, maxCompensationRad);
}

}  // namespace hexagrav
