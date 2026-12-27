# Changelog

All notable changes to **HexaGrav** are documented in this file following [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and [Semantic Versioning](https://semver.org/).

## [1.0.0] - 2026-12-27

### Added
- Hardware-agnostic C++11/C++17 zero-heap core engine under `src/` and `include/hexagrav/HexaGrav.hpp`:
  - `Kinematics`: closed-form 3-DOF FK/IK, reach boundary clamping, analytical 3x3 Jacobian, and manipulability index.
  - `GravityComp`: static/quasi-static link weight and stance payload torque estimator (`J^T * F`) supporting body pitch/roll and planetary presets (`Earth`, `Moon`, `Mars`, `Europa`, `Ceres`, `Custom`), plus gravity-sag feedforward mapping.
  - `MotionProfile`: C1 cubic / C2 quintic easing, `sin^2` swing arch, quadratic/cubic Bezier curves, jerk-limited `MotionSmoother1D`, and bilinear `LowPassFilter`.
  - `GaitEngine`: deterministic `Stand`, `Tripod`, `Wave`, and `Ripple` generators with idle deadband stability and attitude leveling.
  - `PowerBudget`: electromechanical joint/leg current estimation, bus voltage sag, brownout risk classification, and staggered startup batch recommendations.
  - `SafetyGuard`: `NaN`/`Inf` fault firewall, joint limit enforcement, angular velocity/acceleration slew limiting, and brownout soft throttling.
  - `ServoAdapter`: `IServoAdapter` / `CallbackServoAdapter`, `PositionalServoMapper`, and closed-loop `Continuous360ServoMapper` with deadband compensation and fault neutral stop.
- Six runnable examples (`01_SingleLeg_IK` through `06_Native_CMake_Demo`).
- PyPI-ready zero-dependency Python companion package (`python/hexagrav_sim`) with pytest suite and `hexagrav-sim` CLI for planetary sweeps and SVG/CSV exports.
- Comprehensive C++ test suite + MCU struct/latency benchmark (`tests/`), CMake package config, Arduino (`library.properties`) + PlatformIO (`library.json`) manifests, and OpenSSF CI/CodeQL/Scorecard workflows.
