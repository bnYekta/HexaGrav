# SPDX-License-Identifier: MIT
"""Closed-form 3-DOF FK/IK, analytical Jacobian, and workspace boundary sweep."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Tuple

from .config import LegGeometryConfig, LegMountConfig

Vec3 = Tuple[float, float, float]
JointAngles = Tuple[float, float, float]


def _clamp(v: float, lo: float, hi: float) -> float:
    if not math.isfinite(v):
        return lo
    return lo if v < lo else (hi if v > hi else v)


def _safe_acos(arg: float) -> float:
    return math.acos(_clamp(arg, -1.0, 1.0))


@dataclass(frozen=True)
class IkResult:
    angles_rad: JointAngles
    workspace_clamped: bool
    joint_limit_clamped: bool
    radial_reach_m: float
    manipulability: float


def body_to_leg_local(foot_body: Vec3, mount: LegMountConfig) -> Vec3:
    dx = foot_body[0] - mount.mount_x_m
    dy = foot_body[1] - mount.mount_y_m
    dz = foot_body[2] - mount.mount_z_m
    cy = math.cos(mount.mount_yaw_rad)
    sy = math.sin(mount.mount_yaw_rad)
    return (dx * cy + dy * sy, -dx * sy + dy * cy, dz)


def leg_local_to_body(foot_local: Vec3, mount: LegMountConfig) -> Vec3:
    cy = math.cos(mount.mount_yaw_rad)
    sy = math.sin(mount.mount_yaw_rad)
    return (
        mount.mount_x_m + foot_local[0] * cy - foot_local[1] * sy,
        mount.mount_y_m + foot_local[0] * sy + foot_local[1] * cy,
        mount.mount_z_m + foot_local[2],
    )


def forward_kinematics(
    angles_rad: JointAngles,
    geom: LegGeometryConfig,
    mount: LegMountConfig | None = None,
) -> Tuple[Vec3, Vec3]:
    """Return `(foot_local, foot_body)` matching Kinematics::forwardKinematics."""
    q0, q1, q2 = angles_rad
    c0, s0 = math.cos(q0), math.sin(q0)
    c1, s1 = math.cos(q1), math.sin(q1)
    c12, s12 = math.cos(q1 + q2), math.sin(q1 + q2)

    r_foot = geom.coxa_length_m + geom.femur_length_m * c1 + geom.tibia_length_m * c12
    z_foot = geom.femur_length_m * s1 + geom.tibia_length_m * s12
    foot_local = (r_foot * c0, r_foot * s0, z_foot)
    foot_body = leg_local_to_body(foot_local, mount) if mount is not None else foot_local
    return foot_local, foot_body


def jacobian_local(angles_rad: JointAngles, geom: LegGeometryConfig) -> List[List[float]]:
    """Compute exact 3x3 translational Jacobian J = d(p_local)/d(q)."""
    q0, q1, q2 = angles_rad
    c0, s0 = math.cos(q0), math.sin(q0)
    c1, s1 = math.cos(q1), math.sin(q1)
    c12, s12 = math.cos(q1 + q2), math.sin(q1 + q2)

    r = geom.coxa_length_m + geom.femur_length_m * c1 + geom.tibia_length_m * c12
    dr_dq1 = -(geom.femur_length_m * s1 + geom.tibia_length_m * s12)
    dr_dq2 = -(geom.tibia_length_m * s12)
    dz_dq1 = geom.femur_length_m * c1 + geom.tibia_length_m * c12
    dz_dq2 = geom.tibia_length_m * c12

    return [
        [-r * s0, dr_dq1 * c0, dr_dq2 * c0],
        [r * c0, dr_dq1 * s0, dr_dq2 * s0],
        [0.0, dz_dq1, dz_dq2],
    ]


def manipulability_index(angles_rad: JointAngles, geom: LegGeometryConfig) -> float:
    _, q1, q2 = angles_rad
    r = geom.coxa_length_m + geom.femur_length_m * math.cos(q1) + geom.tibia_length_m * math.cos(q1 + q2)
    return abs(r * geom.femur_length_m * geom.tibia_length_m * math.sin(q2))


def inverse_kinematics_local(foot_local: Vec3, geom: LegGeometryConfig) -> IkResult:
    """Solve closed-form 3-DOF IK identically to Kinematics::inverseKinematicsLocal."""
    x, y, z = foot_local
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
        return IkResult((0.0, 0.0, -math.pi * 0.5), True, False, 0.0, 0.0)

    r_horiz = math.hypot(x, y)
    q0 = math.atan2(y, x) if r_horiz > 1.0e-5 else 0.0

    l1, l2, l3 = geom.coxa_length_m, geom.femur_length_m, geom.tibia_length_m
    l_fwd = r_horiz - l1
    d_raw = math.hypot(l_fwd, z)

    margin = _clamp(geom.reach_safety_margin_m, 1.0e-4, 0.25 * (l2 + l3))
    min_reach = abs(l2 - l3) + margin
    max_reach = (l2 + l3) - margin
    lo_b = min_reach if min_reach < max_reach else 0.5 * (l2 + l3)
    hi_b = max_reach if max_reach > lo_b else lo_b + 1.0e-5

    ws_clamped = False
    d = d_raw
    if d < lo_b:
        d = lo_b
        ws_clamped = True
    elif d > hi_b:
        d = hi_b
        ws_clamped = True

    l_eff, z_eff = l_fwd, z
    if ws_clamped:
        if d_raw > 1.0e-5:
            scale = d / d_raw
            l_eff = l_fwd * scale
            z_eff = z * scale
        else:
            l_eff, z_eff = d, 0.0

    cos_knee = (l2 * l2 + l3 * l3 - d * d) / (2.0 * l2 * l3)
    q2_raw = _safe_acos(cos_knee) - math.pi

    beta1 = math.atan2(z_eff, l_eff)
    cos_beta2 = (l2 * l2 + d * d - l3 * l3) / (2.0 * l2 * d)
    beta2 = _safe_acos(cos_beta2)
    q1_raw = beta1 + beta2

    q0_c = _clamp(q0, geom.coxa_min_rad, geom.coxa_max_rad)
    q1_c = _clamp(q1_raw, geom.femur_min_rad, geom.femur_max_rad)
    q2_c = _clamp(q2_raw, geom.tibia_min_rad, geom.tibia_max_rad)
    jl_clamped = (q0_c != q0) or (q1_c != q1_raw) or (q2_c != q2_raw)
    angles = (q0_c, q1_c, q2_c)
    return IkResult(
        angles_rad=angles,
        workspace_clamped=ws_clamped,
        joint_limit_clamped=jl_clamped,
        radial_reach_m=r_horiz,
        manipulability=manipulability_index(angles, geom),
    )


def inverse_kinematics_body(
    foot_body: Vec3, geom: LegGeometryConfig, mount: LegMountConfig
) -> IkResult:
    return inverse_kinematics_local(body_to_leg_local(foot_body, mount), geom)


def sweep_workspace(
    geom: LegGeometryConfig,
    r_samples: int = 16,
    z_samples: int = 16,
) -> List[dict]:
    """Sweep radial-vertical workspace plane to evaluate IK accuracy and manipulability."""
    r_min = max(0.02, geom.coxa_length_m + abs(geom.femur_length_m - geom.tibia_length_m) * 0.5)
    r_max = geom.coxa_length_m + geom.femur_length_m + geom.tibia_length_m + 0.03
    z_min = -(geom.femur_length_m + geom.tibia_length_m) * 0.95
    z_max = geom.femur_length_m * 0.6

    rows: List[dict] = []
    for ir in range(r_samples):
        r = r_min + (r_max - r_min) * (ir / max(1, r_samples - 1))
        for iz in range(z_samples):
            z = z_min + (z_max - z_min) * (iz / max(1, z_samples - 1))
            ik = inverse_kinematics_local((r, 0.0, z), geom)
            fk_local, _ = forward_kinematics(ik.angles_rad, geom, None)
            err_mm = math.sqrt(
                (fk_local[0] - r) ** 2 + fk_local[1] ** 2 + (fk_local[2] - z) ** 2
            ) * 1000.0
            rows.append(
                {
                    "r_m": round(r, 5),
                    "z_m": round(z, 5),
                    "coxa_rad": round(ik.angles_rad[0], 5),
                    "femur_rad": round(ik.angles_rad[1], 5),
                    "tibia_rad": round(ik.angles_rad[2], 5),
                    "clamped": ik.workspace_clamped or ik.joint_limit_clamped,
                    "manipulability": round(ik.manipulability, 7),
                    "roundtrip_err_mm": round(err_mm, 5),
                }
            )
    return rows
