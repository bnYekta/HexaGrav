# SPDX-License-Identifier: MIT
"""Configuration dataclasses and planetary gravity constants mirroring HexaGravConfig.h."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, Tuple

GRAVITY_PRESETS: Dict[str, float] = {
    "Ceres": 0.28,
    "Europa": 1.315,
    "Moon": 1.625,
    "Mars": 3.72076,
    "Earth": 9.80665,
}


@dataclass(frozen=True)
class LegMountConfig:
    mount_x_m: float
    mount_y_m: float
    mount_z_m: float
    mount_yaw_rad: float


@dataclass(frozen=True)
class LegGeometryConfig:
    coxa_length_m: float = 0.045
    femur_length_m: float = 0.085
    tibia_length_m: float = 0.145
    coxa_mass_kg: float = 0.065
    femur_mass_kg: float = 0.085
    tibia_mass_kg: float = 0.055
    coxa_com_ratio: float = 0.50
    femur_com_ratio: float = 0.45
    tibia_com_ratio: float = 0.42
    coxa_min_rad: float = -0.85
    coxa_max_rad: float = 0.85
    femur_min_rad: float = -1.35
    femur_max_rad: float = 1.35
    tibia_min_rad: float = -2.60
    tibia_max_rad: float = -0.20
    reach_safety_margin_m: float = 0.002


@dataclass(frozen=True)
class ActuatorPowerConfig:
    torque_constant_nm_per_a: float = 1.15
    gear_efficiency: float = 0.82
    static_friction_torque_nm: float = 0.03
    no_load_current_per_servo_a: float = 0.06
    stall_torque_nm: float = 2.45
    nominal_bus_voltage_v: float = 6.0
    source_internal_resistance_ohm: float = 0.06
    brownout_cutoff_voltage_v: float = 4.95
    max_continuous_total_current_a: float = 10.0


@dataclass
class HexapodConfig:
    body_mass_kg: float = 1.45
    payload_mass_kg: float = 0.25
    nominal_stance_radius_m: float = 0.140
    nominal_stand_height_m: float = 0.105
    gravity_mps2: float = 9.80665
    leg_geometry: LegGeometryConfig = field(default_factory=LegGeometryConfig)
    power: ActuatorPowerConfig = field(default_factory=ActuatorPowerConfig)
    leg_mounts: Tuple[LegMountConfig, ...] = field(default_factory=tuple)


def make_default_config(gravity_mps2: float = 9.80665) -> HexapodConfig:
    """Return a hardware-agnostic generic reference configuration identical to C++ defaults."""
    fx, fy = 0.095, 0.065
    mx, my = 0.000, 0.090
    mounts = (
        LegMountConfig(fx, -fy, 0.0, -math.pi / 3.0),
        LegMountConfig(mx, -my, 0.0, -math.pi / 2.0),
        LegMountConfig(-fx, -fy, 0.0, -2.0 * math.pi / 3.0),
        LegMountConfig(-fx, fy, 0.0, 2.0 * math.pi / 3.0),
        LegMountConfig(mx, my, 0.0, math.pi / 2.0),
        LegMountConfig(fx, fy, 0.0, math.pi / 3.0),
    )
    return HexapodConfig(
        gravity_mps2=gravity_mps2,
        leg_mounts=mounts,
    )
