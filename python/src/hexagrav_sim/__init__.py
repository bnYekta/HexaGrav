# SPDX-License-Identifier: MIT
"""Pure-Python analytical kinematics and planetary gravity companion for HexaGrav."""

from .config import (
    GRAVITY_PRESETS,
    ActuatorPowerConfig,
    HexapodConfig,
    LegGeometryConfig,
    LegMountConfig,
    make_default_config,
)
from .gravity import (
    PlanetMetrics,
    compare_planets,
    estimate_hexapod_torques,
    estimate_power_budget,
    export_planets_csv,
    render_planetary_svg,
)
from .kinematics import (
    forward_kinematics,
    inverse_kinematics_body,
    inverse_kinematics_local,
    jacobian_local,
    manipulability_index,
    sweep_workspace,
)

__version__ = "1.0.0"

__all__ = [
    "GRAVITY_PRESETS",
    "ActuatorPowerConfig",
    "HexapodConfig",
    "LegGeometryConfig",
    "LegMountConfig",
    "PlanetMetrics",
    "compare_planets",
    "estimate_hexapod_torques",
    "estimate_power_budget",
    "export_planets_csv",
    "forward_kinematics",
    "inverse_kinematics_body",
    "inverse_kinematics_local",
    "jacobian_local",
    "make_default_config",
    "manipulability_index",
    "render_planetary_svg",
    "sweep_workspace",
]
