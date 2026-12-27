# SPDX-License-Identifier: MIT
"""Command-line interface (`hexagrav-sim`) for planetary torque & workspace analysis."""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
from typing import Sequence

from .config import make_default_config
from .gravity import compare_planets, export_planets_csv, render_planetary_svg
from .kinematics import sweep_workspace


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="hexagrav-sim",
        description="HexaGrav analytical kinematics, planetary torque, and power-budget CLI.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_planet = sub.add_parser(
        "compare-planets",
        help="Compare static joint torques and bus current across Ceres/Europa/Moon/Mars/Earth.",
    )
    p_planet.add_argument("--stance-legs", type=int, default=3, help="Supporting legs (1..6)")
    p_planet.add_argument("--pitch-deg", type=float, default=0.0, help="Body pitch tilt (deg)")
    p_planet.add_argument("--roll-deg", type=float, default=0.0, help="Body roll tilt (deg)")
    p_planet.add_argument("--csv", type=Path, default=None, help="Optional output CSV path")
    p_planet.add_argument("--svg", type=Path, default=None, help="Optional output SVG path")

    p_ws = sub.add_parser(
        "sweep-workspace",
        help="Evaluate 3-DOF FK/IK round-trip accuracy and manipulability over R-Z workspace grid.",
    )
    p_ws.add_argument("--r-samples", type=int, default=16)
    p_ws.add_argument("--z-samples", type=int, default=16)
    p_ws.add_argument("--csv", type=Path, default=None, help="Optional output CSV path")

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "compare-planets":
        metrics = compare_planets(
            stance_legs=args.stance_legs,
            body_pitch_rad=math.radians(args.pitch_deg),
            body_roll_rad=math.radians(args.roll_deg),
        )
        for m in metrics:
            print(
                f"{m.planet:7s} | g={m.gravity_mps2:7.3f} m/s^2 | "
                f"femur_peak={m.femur_peak_torque_nm:6.4f} Nm | "
                f"I_bus={m.total_current_a:5.2f} A | V_bus={m.bus_voltage_v:.2f} V"
            )
        if args.csv is not None:
            export_planets_csv(metrics, args.csv)
        if args.svg is not None:
            render_planetary_svg(metrics, args.svg)
        return 0

    if args.command == "sweep-workspace":
        cfg = make_default_config()
        rows = sweep_workspace(cfg.leg_geometry, args.r_samples, args.z_samples)
        unclamped = [r for r in rows if not r["clamped"]]
        max_err = max((r["roundtrip_err_mm"] for r in unclamped), default=0.0)
        print(
            f"Workspace points={len(rows)} | reachable={len(unclamped)} | "
            f"max_unclamped_roundtrip_err={max_err:.6f} mm"
        )
        if args.csv is not None:
            args.csv.parent.mkdir(parents=True, exist_ok=True)
            with args.csv.open("w", newline="", encoding="utf-8") as fh:
                writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
                writer.writeheader()
                writer.writerows(rows)
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main())
