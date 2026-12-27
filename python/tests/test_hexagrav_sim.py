# SPDX-License-Identifier: MIT
"""pytest suite verifying analytical kinematics, gravity monotonicity, and CLI exports."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from hexagrav_sim.cli import main as cli_main
from hexagrav_sim.config import make_default_config
from hexagrav_sim.gravity import compare_planets, estimate_leg_torques
from hexagrav_sim.kinematics import (
    forward_kinematics,
    inverse_kinematics_body,
    inverse_kinematics_local,
    jacobian_local,
    sweep_workspace,
)


def test_fk_ik_roundtrip_and_clamping() -> None:
    cfg = make_default_config()
    geom = cfg.leg_geometry
    target = (0.145, 0.020, -0.105)
    ik = inverse_kinematics_local(target, geom)
    assert not ik.workspace_clamped
    assert not ik.joint_limit_clamped
    fk_local, _ = forward_kinematics(ik.angles_rad, geom, None)
    assert fk_local[0] == pytest.approx(target[0], abs=1e-5)
    assert fk_local[1] == pytest.approx(target[1], abs=1e-5)
    assert fk_local[2] == pytest.approx(target[2], abs=1e-5)

    # Out-of-reach targets must clamp cleanly with zero NaN.
    far_ik = inverse_kinematics_local((5.0, -5.0, 5.0), geom)
    assert far_ik.workspace_clamped
    assert all(math.isfinite(a) for a in far_ik.angles_rad)

    nan_ik = inverse_kinematics_local((float("nan"), 0.0, -0.1), geom)
    assert all(math.isfinite(a) for a in nan_ik.angles_rad)


def test_analytical_jacobian_matches_finite_difference() -> None:
    cfg = make_default_config()
    geom = cfg.leg_geometry
    q = (0.18, 0.35, -1.65)
    jac = jacobian_local(q, geom)
    eps = 1e-6

    for col in range(3):
        dq = [0.0, 0.0, 0.0]
        dq[col] = eps
        f_plus, _ = forward_kinematics((q[0] + dq[0], q[1] + dq[1], q[2] + dq[2]), geom)
        f_minus, _ = forward_kinematics((q[0] - dq[0], q[1] - dq[1], q[2] - dq[2]), geom)
        for row in range(3):
            fd = (f_plus[row] - f_minus[row]) / (2.0 * eps)
            assert jac[row][col] == pytest.approx(fd, abs=1e-5)


def test_gravity_monotonicity_across_planets() -> None:
    metrics = compare_planets(stance_legs=3)
    names = [m.planet for m in metrics]
    assert names == ["Ceres", "Europa", "Moon", "Mars", "Earth"]
    for i in range(len(metrics) - 1):
        assert metrics[i].femur_peak_torque_nm < metrics[i + 1].femur_peak_torque_nm
        assert metrics[i].total_current_a < metrics[i + 1].total_current_a


def test_tilted_body_produces_nonzero_coxa_torque() -> None:
    cfg = make_default_config(9.80665)
    mount = cfg.leg_mounts[0]
    foot_body = (
        mount.mount_x_m + cfg.nominal_stance_radius_m * math.cos(mount.mount_yaw_rad),
        mount.mount_y_m + cfg.nominal_stance_radius_m * math.sin(mount.mount_yaw_rad),
        -cfg.nominal_stand_height_m,
    )
    angles = inverse_kinematics_body(foot_body, cfg.leg_geometry, mount).angles_rad
    tau_flat = estimate_leg_torques(angles, cfg, 0, 1.0 / 3.0, 0.0, 0.0)
    tau_tilt = estimate_leg_torques(angles, cfg, 0, 1.0 / 3.0, 0.25, 0.20)
    assert abs(tau_tilt[0]) > abs(tau_flat[0]) + 1e-2


def test_workspace_sweep_and_cli_exports(tmp_path: Path) -> None:
    cfg = make_default_config()
    rows = sweep_workspace(cfg.leg_geometry, r_samples=8, z_samples=8)
    assert len(rows) == 64
    reachable = [r for r in rows if not r["clamped"]]
    assert len(reachable) > 10
    assert max(r["roundtrip_err_mm"] for r in reachable) < 1e-3

    csv_out = tmp_path / "planets.csv"
    svg_out = tmp_path / "planets.svg"
    rc = cli_main(["compare-planets", "--csv", str(csv_out), "--svg", str(svg_out)])
    assert rc == 0
    assert csv_out.exists()
    assert svg_out.exists()
    svg_text = svg_out.read_text(encoding="utf-8")
    assert "<svg" in svg_text and "Mars" in svg_text and "Earth" in svg_text
    assert "right axis" in svg_text and "0.454 Nm" in svg_text and "3.67 A" in svg_text
