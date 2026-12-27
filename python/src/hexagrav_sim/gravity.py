# SPDX-License-Identifier: MIT
"""Static planetary gravity compensation, power budget comparison, and SVG report generation."""

from __future__ import annotations

import csv
from dataclasses import dataclass
import html
import math
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

from .config import GRAVITY_PRESETS, ActuatorPowerConfig, HexapodConfig, make_default_config
from .kinematics import inverse_kinematics_body, jacobian_local

Torques = Tuple[float, float, float]


@dataclass(frozen=True)
class PlanetMetrics:
    planet: str
    gravity_mps2: float
    stance_legs: int
    femur_peak_torque_nm: float
    tibia_peak_torque_nm: float
    total_current_a: float
    bus_voltage_v: float
    voltage_margin_v: float


def compute_body_gravity_vector(
    gravity_mps2: float, body_pitch_rad: float = 0.0, body_roll_rad: float = 0.0
) -> Tuple[float, float, float]:
    cr, sr = math.cos(body_roll_rad), math.sin(body_roll_rad)
    cp, sp = math.cos(body_pitch_rad), math.sin(body_pitch_rad)
    return (-gravity_mps2 * sp, gravity_mps2 * cp * sr, -gravity_mps2 * cp * cr)


def estimate_leg_torques(
    angles_rad: Tuple[float, float, float],
    cfg: HexapodConfig,
    leg_index: int,
    load_share: float,
    body_pitch_rad: float = 0.0,
    body_roll_rad: float = 0.0,
) -> Torques:
    g_body = compute_body_gravity_vector(cfg.gravity_mps2, body_pitch_rad, body_roll_rad)
    yaw_m = cfg.leg_mounts[leg_index].mount_yaw_rad
    cy, sy = math.cos(yaw_m), math.sin(yaw_m)
    gx = g_body[0] * cy + g_body[1] * sy
    gy = -g_body[0] * sy + g_body[1] * cy
    gz = g_body[2]

    q0, q1, q2 = angles_rad
    c0, s0 = math.cos(q0), math.sin(q0)
    c1, s1 = math.cos(q1), math.sin(q1)
    c12, s12 = math.cos(q1 + q2), math.sin(q1 + q2)

    geom = cfg.leg_geometry
    r1 = geom.coxa_com_ratio * geom.coxa_length_m
    tau0 = -(geom.coxa_mass_kg * (-r1 * s0 * gx + r1 * c0 * gy))

    r2 = geom.coxa_length_m + geom.femur_com_ratio * geom.femur_length_m * c1
    dr2 = -(geom.femur_com_ratio * geom.femur_length_m * s1)
    dz2 = geom.femur_com_ratio * geom.femur_length_m * c1
    tau0 += -(geom.femur_mass_kg * (-r2 * s0 * gx + r2 * c0 * gy))
    tau1 = -(geom.femur_mass_kg * (dr2 * c0 * gx + dr2 * s0 * gy + dz2 * gz))

    l3c = geom.tibia_com_ratio * geom.tibia_length_m
    r3 = geom.coxa_length_m + geom.femur_length_m * c1 + l3c * c12
    dr3_1 = -(geom.femur_length_m * s1 + l3c * s12)
    dr3_2 = -(l3c * s12)
    dz3_1 = geom.femur_length_m * c1 + l3c * c12
    dz3_2 = l3c * c12

    tau0 += -(geom.tibia_mass_kg * (-r3 * s0 * gx + r3 * c0 * gy))
    tau1 += -(geom.tibia_mass_kg * (dr3_1 * c0 * gx + dr3_1 * s0 * gy + dz3_1 * gz))
    tau2 = -(geom.tibia_mass_kg * (dr3_2 * c0 * gx + dr3_2 * s0 * gy + dz3_2 * gz))

    if load_share > 0.0:
        j = jacobian_local(angles_rad, geom)
        total_mass = cfg.body_mass_kg + cfg.payload_mass_kg
        fx = load_share * total_mass * gx
        fy = load_share * total_mass * gy
        fz = load_share * total_mass * gz
        tau0 += j[0][0] * fx + j[1][0] * fy + j[2][0] * fz
        tau1 += j[0][1] * fx + j[1][1] * fy + j[2][1] * fz
        tau2 += j[0][2] * fx + j[1][2] * fy + j[2][2] * fz

    return (tau0, tau1, tau2)


def estimate_hexapod_torques(
    pose: Sequence[Tuple[float, float, float]],
    in_stance: Sequence[bool],
    cfg: HexapodConfig,
    body_pitch_rad: float = 0.0,
    body_roll_rad: float = 0.0,
) -> List[Torques]:
    stance_cnt = sum(1 for s in in_stance if s)
    share = (1.0 / stance_cnt) if stance_cnt > 0 else 0.0
    return [
        estimate_leg_torques(
            pose[i], cfg, i, share if in_stance[i] else 0.0, body_pitch_rad, body_roll_rad
        )
        for i in range(6)
    ]


def estimate_joint_current_a(torque_nm: float, pcfg: ActuatorPowerConfig) -> float:
    return pcfg.no_load_current_per_servo_a + (
        abs(torque_nm) + pcfg.static_friction_torque_nm
    ) / (pcfg.torque_constant_nm_per_a * pcfg.gear_efficiency)


def estimate_power_budget(
    torques_all: Sequence[Torques], pcfg: ActuatorPowerConfig
) -> Tuple[float, float, float]:
    total_i = sum(estimate_joint_current_a(t, pcfg) for leg in torques_all for t in leg)
    v_bus = pcfg.nominal_bus_voltage_v - total_i * pcfg.source_internal_resistance_ohm
    margin = v_bus - pcfg.brownout_cutoff_voltage_v
    return total_i, v_bus, margin


def compare_planets(
    stance_legs: int = 3,
    body_pitch_rad: float = 0.0,
    body_roll_rad: float = 0.0,
    base_cfg: HexapodConfig | None = None,
) -> List[PlanetMetrics]:
    """Compute planetary torque & electrical power comparison for reference nominal stance."""
    template = base_cfg or make_default_config()
    in_stance = [i % 2 == 0 for i in range(6)] if stance_legs == 3 else [True] * 6
    if stance_legs not in (3, 6):
        clamped_legs = max(1, min(6, stance_legs))
        in_stance = [i < clamped_legs for i in range(6)]

    pose: List[Tuple[float, float, float]] = []
    for mount in template.leg_mounts:
        fx = mount.mount_x_m + template.nominal_stance_radius_m * math.cos(mount.mount_yaw_rad)
        fy = mount.mount_y_m + template.nominal_stance_radius_m * math.sin(mount.mount_yaw_rad)
        fz = mount.mount_z_m - template.nominal_stand_height_m
        pose.append(inverse_kinematics_body((fx, fy, fz), template.leg_geometry, mount).angles_rad)

    results: List[PlanetMetrics] = []
    for name, g_val in GRAVITY_PRESETS.items():
        cfg = make_default_config(g_val)
        cfg.body_mass_kg = template.body_mass_kg
        cfg.payload_mass_kg = template.payload_mass_kg
        cfg.leg_geometry = template.leg_geometry
        cfg.power = template.power
        torques = estimate_hexapod_torques(pose, in_stance, cfg, body_pitch_rad, body_roll_rad)
        total_i, v_bus, margin = estimate_power_budget(torques, cfg.power)
        femur_peak = max(abs(t[1]) for t in torques)
        tibia_peak = max(abs(t[2]) for t in torques)
        results.append(
            PlanetMetrics(
                planet=name,
                gravity_mps2=g_val,
                stance_legs=sum(1 for s in in_stance if s),
                femur_peak_torque_nm=femur_peak,
                tibia_peak_torque_nm=tibia_peak,
                total_current_a=total_i,
                bus_voltage_v=v_bus,
                voltage_margin_v=margin,
            )
        )
    return results


def export_planets_csv(metrics: Iterable[PlanetMetrics], output_path: str | Path) -> Path:
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(
            [
                "planet",
                "gravity_mps2",
                "stance_legs",
                "femur_peak_torque_nm",
                "tibia_peak_torque_nm",
                "total_current_a",
                "bus_voltage_v",
                "voltage_margin_v",
            ]
        )
        for m in metrics:
            writer.writerow(
                [
                    m.planet,
                    f"{m.gravity_mps2:.5f}",
                    m.stance_legs,
                    f"{m.femur_peak_torque_nm:.5f}",
                    f"{m.tibia_peak_torque_nm:.5f}",
                    f"{m.total_current_a:.4f}",
                    f"{m.bus_voltage_v:.4f}",
                    f"{m.voltage_margin_v:.4f}",
                ]
            )
    return path


def _nice_axis_max(peak_value: float, step_candidates: Sequence[float]) -> float:
    target = max(1.0e-4, peak_value * 1.12)
    for step in step_candidates:
        axis_max = step * 4.0
        if axis_max >= target:
            return axis_max
    return math.ceil(target / 4.0) * 4.0


def render_planetary_svg(metrics: List[PlanetMetrics], output_path: str | Path) -> Path:
    """Render a publication-grade dual-axis vector comparison SVG (no matplotlib dependency)."""
    path = Path(output_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    width, height = 840, 440
    margin_l, margin_r, margin_t, margin_b = 88, 88, 86, 78
    chart_w = width - margin_l - margin_r
    chart_h = height - margin_t - margin_b

    peak_torque = max([m.femur_peak_torque_nm for m in metrics] + [0.05])
    peak_curr = max([m.total_current_a for m in metrics] + [0.5])
    axis_max_torque = _nice_axis_max(
        peak_torque, (0.025, 0.05, 0.10, 0.125, 0.15, 0.25, 0.5, 1.0, 2.5, 5.0)
    )
    axis_max_curr = _nice_axis_max(peak_curr, (0.25, 0.5, 1.0, 1.5, 2.0, 2.5, 5.0, 10.0))

    n = max(1, len(metrics))
    group_w = chart_w / n
    bar_w = min(42.0, group_w * 0.29)
    gap = 12.0

    lines: List[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#0f172a" rx="12"/>',
        '<text x="420" y="30" fill="#f8fafc" font-family="Segoe UI, Arial, sans-serif" font-size="16" font-weight="700" text-anchor="middle">HexaGrav Analytical Static Femur Torque &amp; 18-Servo Bus Current</text>',
        '<text x="420" y="50" fill="#94a3b8" font-family="Segoe UI, Arial, sans-serif" font-size="11.5" text-anchor="middle">Synthetic math output (generic reference geometry: 1.70 kg total mass, 3-leg tripod stance)</text>',
        # Legend centered under subtitle
        '<rect x="195" y="61" width="12" height="10" fill="#38bdf8" rx="2"/>',
        '<text x="213" y="70" fill="#bae6fd" font-family="Segoe UI, Arial, sans-serif" font-size="11.5">Peak Femur Torque (Nm, left axis)</text>',
        '<rect x="445" y="61" width="12" height="10" fill="#f59e0b" rx="2"/>',
        '<text x="463" y="70" fill="#fde68a" font-family="Segoe UI, Arial, sans-serif" font-size="11.5">Estimated Total Current (A, right axis)</text>',
    ]

    # Left & Right Y-axis titles (rotated cleanly along margins)
    cy_mid = margin_t + chart_h * 0.5
    lines.append(
        f'<text x="22" y="{cy_mid:.1f}" fill="#38bdf8" font-family="Segoe UI, Arial, sans-serif" font-size="11.5" font-weight="600" text-anchor="middle" transform="rotate(-90 22 {cy_mid:.1f})">Peak Femur Torque (Nm)</text>'
    )
    lines.append(
        f'<text x="{width - 20}" y="{cy_mid:.1f}" fill="#f59e0b" font-family="Segoe UI, Arial, sans-serif" font-size="11.5" font-weight="600" text-anchor="middle" transform="rotate(90 {width - 20} {cy_mid:.1f})">Estimated 18-Servo Current (A)</text>'
    )

    # 4 intervals -> 5 aligned grid ticks for both left (Nm) and right (A) axes
    for step_idx in range(5):
        frac = step_idx / 4.0
        y = margin_t + chart_h * (1.0 - frac)
        val_t = axis_max_torque * frac
        val_i = axis_max_curr * frac
        stroke = "#334155" if step_idx == 0 else "#1e293b"
        sw = "1.5" if step_idx == 0 else "1"
        lines.append(
            f'<line x1="{margin_l}" y1="{y:.1f}" x2="{width - margin_r}" y2="{y:.1f}" stroke="{stroke}" stroke-width="{sw}"/>'
        )
        lines.append(
            f'<text x="{margin_l - 8}" y="{y + 4:.1f}" fill="#7dd3fc" font-family="Consolas, monospace" font-size="10.5" text-anchor="end">{val_t:.2f} Nm</text>'
        )
        lines.append(
            f'<text x="{width - margin_r + 8}" y="{y + 4:.1f}" fill="#fcd34d" font-family="Consolas, monospace" font-size="10.5" text-anchor="start">{val_i:.2f} A</text>'
        )

    # Crisp left & right vertical axis borders
    lines.append(
        f'<line x1="{margin_l}" y1="{margin_t}" x2="{margin_l}" y2="{margin_t + chart_h}" stroke="#334155" stroke-width="1.2"/>'
    )
    lines.append(
        f'<line x1="{width - margin_r}" y1="{margin_t}" x2="{width - margin_r}" y2="{margin_t + chart_h}" stroke="#334155" stroke-width="1.2"/>'
    )

    for idx, m in enumerate(metrics):
        cx = margin_l + group_w * (idx + 0.5)
        h_t = (m.femur_peak_torque_nm / axis_max_torque) * chart_h
        y_t = margin_t + chart_h - h_t
        x_t = cx - bar_w - gap * 0.5

        h_i = (m.total_current_a / axis_max_curr) * chart_h
        y_i = margin_t + chart_h - h_i
        x_i = cx + gap * 0.5

        lines.append(
            f'<rect x="{x_t:.1f}" y="{y_t:.1f}" width="{bar_w:.1f}" height="{h_t:.1f}" fill="#38bdf8" rx="3"/>'
        )
        lines.append(
            f'<text x="{x_t + bar_w * 0.5:.1f}" y="{y_t - 6:.1f}" fill="#7dd3fc" font-family="Consolas, monospace" font-size="9.5" text-anchor="middle">{m.femur_peak_torque_nm:.3f} Nm</text>'
        )
        lines.append(
            f'<rect x="{x_i:.1f}" y="{y_i:.1f}" width="{bar_w:.1f}" height="{h_i:.1f}" fill="#f59e0b" rx="3"/>'
        )
        lines.append(
            f'<text x="{x_i + bar_w * 0.5:.1f}" y="{y_i - 6:.1f}" fill="#fcd34d" font-family="Consolas, monospace" font-size="9.5" text-anchor="middle">{m.total_current_a:.2f} A</text>'
        )
        lines.append(
            f'<text x="{cx:.1f}" y="{margin_t + chart_h + 21}" fill="#f1f5f9" font-family="Segoe UI, Arial, sans-serif" font-size="12.5" font-weight="600" text-anchor="middle">{html.escape(m.planet)}</text>'
        )
        lines.append(
            f'<text x="{cx:.1f}" y="{margin_t + chart_h + 38}" fill="#94a3b8" font-family="Consolas, monospace" font-size="10" text-anchor="middle">g = {m.gravity_mps2:.3f} m/s^2</text>'
        )

    lines.append("</svg>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path
