# HexaGrav

**Zero-heap, hardware-agnostic hexapod kinematics, planetary gravity-compensation torque estimation, multi-gait trajectory engine, power/brownout budgeting, and servo abstraction library for constrained microcontrollers and robotics simulations.**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![CI](https://github.com/bnYekta/HexaGrav/actions/workflows/ci.yml/badge.svg)](https://github.com/bnYekta/HexaGrav/actions/workflows/ci.yml)
[![CodeQL](https://github.com/bnYekta/HexaGrav/actions/workflows/codeql.yml/badge.svg)](https://github.com/bnYekta/HexaGrav/actions/workflows/codeql.yml)
[![OpenSSF Scorecard](https://api.scorecard.dev/projects/github.com/bnYekta/HexaGrav/badge)](https://scorecard.dev/viewer/?platform=github.com&name=github.com/bnYekta/HexaGrav)
[![Platform Ready](https://img.shields.io/badge/Targets-Arduino%20|%20ESP32--S%20|%20PlatformIO%20|%20CMake%20|%20PyPI-success.svg)](library.json)

---

## Why HexaGrav?

Multi-legged locomotion stacks such as ROS2 / MoveIt2 require Linux hosts, gigabytes of RAM, and complex build toolchains. Conversely, microcontroller-class hexapods built on **Arduino Mega 2560, ESP32-S, RP2040, and STM32** by robotics teams, STEM classrooms, and low-cost planetary rover analog researchers routinely depend on fragmented, copy-pasted trigonometry that suffers from:

- Unchecked `acos` / denominator singularities causing **`NaN` propagation** at workspace limits,
- Blocking `delay()` loops that stall IMU filtering and radio telemetry,
- Servo jitter, gearbox impact shock, and sudden **power-rail brownouts** caused by uncompensated gravitational holding torque during Earth-gravity testing.

**HexaGrav** fills this infrastructure gap with a deterministic, **zero-heap static-memory C++11/C++17 library** (compatible with AVR/Arduino, ESP32, RP2040, and CMake) paired with a pure-Python analytical verification companion (**`hexagrav-sim`**).

---

## Visual Overview

### Control & Safety Architecture

```mermaid
flowchart LR
    CMD["Command + Attitude<br/>(vx, vy, wz, Pitch/Roll)"] --> GAIT["GaitEngine<br/>(Tripod / Wave / Ripple)"]
    GAIT --> IK["Kinematics<br/>(3-DOF IK + 3x3 Jacobian)"]
    ENV["Gravity Preset<br/>(Earth/Moon/Mars/Europa/Ceres)"] --> GRAV["GravityComp<br/>(Links + J^T F + Sag FF)"]
    IK --> GRAV
    GRAV --> PWR["PowerBudget<br/>(Bus Current & Brownout)"]
    IK --> SAFE["SafetyGuard<br/>(NaN Firewall & Slew Limit)"]
    PWR --> SAFE
    SAFE --> ADP["IServoAdapter<br/>(Positional & 360-deg Closed Loop)"]
```

### Synthetic Planetary Scaling (`hexagrav-sim`)

*Note: The chart below is pure mathematical simulation output computed from default generic reference geometry (`1.70 kg` total mass, 3-leg Tripod stance) via `hexagrav-sim`—it does not depict or derive from any physical prototype.*

![HexaGrav Analytical Static Femur Torque and 18-Servo Bus Current Comparison](docs/assets/planetary_torque_comparison.svg)

---

## Feature Matrix

| Module | Capabilities |
| --- | --- |
| **`Kinematics`** | Closed-form 3-DOF leg IK/FK, safe radial boundary clamping, analytical 3×3 translational Jacobian, scalar manipulability index (`\|det(J)\|`), joint limits. |
| **`GravityComp`** | Per-joint static & quasi-static holding torques combining link self-weight and shared stance ground reaction ($\mathbf{J}^T\mathbf{F}$) across tilted body pitch/roll; compliance feedforward mapping (`torqueToFeedforwardRad`). |
| **Planetary Presets** | First-class gravity environments (`EARTH = 9.80665`, `MOON = 1.625`, `MARS = 3.72076`, `EUROPA = 1.315`, `CERES = 0.28`, `Custom`), plus shock multiplier `verticalAccelLoadFactor`. |
| **`MotionProfile`** | C1 cubic / C2 quintic easing, `sin^2` soft-touchdown swing arch, quadratic/cubic Bezier evaluation, jerk-bounded 1D smoother (`MotionSmoother1D`), Tustin bilinear digital `LowPassFilter`. |
| **`GaitEngine`** | Deterministic `Stand`, `Tripod`, `Wave`, and `Ripple` cycle generators with idle deadband lock (zero drift when commanded neutral) and pitch/roll body leveling. |
| **`PowerBudget`** | Torque-to-current estimation across all 18 joints, loaded voltage-sag modeling, brownout risk tiers, recommended throttle scaling, and staggered startup batch sizing. |
| **`SafetyGuard`** | `NaN`/`Inf` firewall latching last safe pose on fault, mechanical bound clamping, angular velocity & acceleration rate limits, brownout soft throttling. |
| **`ServoAdapter`** | Hardware-agnostic `IServoAdapter` & `CallbackServoAdapter`; `PositionalServoMapper` (PWM + gravity-sag offset) & closed-loop `Continuous360ServoMapper` (angle wrapping, deadband punch, fault neutral stop). |
| **`hexagrav-sim`** | Zero-dependency PyPI-ready Python companion package matching C++ equations bit-for-bit, with `hexagrav-sim compare-planets` & `sweep-workspace` CSV/SVG exporters. |

---

## Quick Start

### Arduino IDE / PlatformIO

Add HexaGrav via Arduino Library Manager / PlatformIO (`library.properties` & `library.json` included) and include `#include <HexaGrav.h>`:

```cpp
#include <HexaGrav.h>

using namespace hexagrav;

HexapodConfig cfg = makeDefaultHexapodConfig(GravityPreset::Mars);
GaitEngine gait;
SafetyGuard safety;

void setup() {
  GaitCommand stand{};
  stand.gait = GaitType::Stand;
  const HexapodFootTargets feet = gait.update(stand, cfg, 0.02f);

  JointAngles initPose[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    initPose[i] =
        Kinematics::inverseKinematicsBody(feet.footBody[i], cfg.legGeometry, cfg.legMounts[i]).angles;
  }
  safety.reset(initPose);
}

void loop() {
  GaitCommand walk{};
  walk.gait = GaitType::Tripod;
  walk.vxNormalized = 0.6f;

  const HexapodFootTargets feet = gait.update(walk, cfg, 0.02f);
  JointAngles ik[kNumLegs], safe[kNumLegs];
  for (uint8_t i = 0U; i < kNumLegs; ++i) {
    ik[i] = Kinematics::inverseKinematicsBody(feet.footBody[i], cfg.legGeometry, cfg.legMounts[i]).angles;
  }

  const GravityCompResult grav = GravityComp::estimateHexapodTorques(ik, feet.inStance, cfg);
  const PowerBudgetReport pwr = PowerBudget::evaluate(grav, cfg.power);
  safety.enforce(ik, cfg, 0.02f, &pwr, safe);
}
```

### CMake (Native C++ / ROS2 / Simulators)

```bash
cmake -B build -DHEXAGRAV_STRICT_WARNINGS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Downstream `CMakeLists.txt`:

```cmake
find_package(HexaGrav CONFIG REQUIRED)
target_link_libraries(my_robot_node PRIVATE HexaGrav::hexagrav)
```

### Python Companion (`hexagrav-sim`)

```bash
pip install -e ./python
hexagrav-sim compare-planets --csv planets.csv --svg planets.svg
hexagrav-sim sweep-workspace --csv workspace.csv
```

---

## Real Measured Performance

- **Canonical Host Benchmark** (`AMD Ryzen 7 9850X3D`, `Clang 22.1.8` Release, `C++17`, `50,000` iterations):
  - Single-leg closed-form IK + 3×3 Jacobian: **`45.8 ns` (`0.046 µs`)**
  - Complete 18-DOF Tripod tick (`GaitEngine` + 6×`IK` + `GravityComp` + `PowerBudget` + `SafetyGuard`): **`792.5 ns` (`0.792 µs`)**
- **Memory & Footprint**:
  - `sizeof(HexapodConfig)` = `272 B`, `sizeof(SafetyGuard)` = `148 B`, `sizeof(GaitEngine)` = `28 B`, **0 bytes heap allocation** in `src/`.
  - **Arduino Mega 2560** (`arduino:avr:mega`, `03_Hexapod_TripodGait_Demo`): **`23,942 B` Flash (`9%`)**, **`847 B` SRAM (`10%`)**.
  - **ESP32-S3** (`esp32:esp32:esp32s3`, `03_Hexapod_TripodGait_Demo`): **`275,265 B` Flash (`21%`)**, **`18,836 B` SRAM (`5%`)**.

See [docs/BENCHMARKS.md](docs/BENCHMARKS.md) for all struct sizes and all 5 Arduino Mega 2560 + ESP32-S3 sketch measurements. *(Note: Dynamic CI, CodeQL, and OpenSSF Scorecard badges populate automatically after the first workflow runs on GitHub.)*

---

## Ecosystem Compatibility & Non-Goal Disclaimer

> **HexaGrav is strictly a hardware-agnostic software library. It does not bundle proprietary mechanical CAD, PCB schematics, or chassis-specific designs—bring your own frame and electronics.**

Users configure custom link lengths, link masses, center-of-mass ratios, mounting frames, gravity constants, and servo driver bindings through clean caller-owned C++ structs (`HexapodConfig`, `IServoAdapter`, `PositionalServoConfig`, `Continuous360ServoConfig`). See [docs/ADAPTER_GUIDE.md](docs/ADAPTER_GUIDE.md) for integration examples with Arduino `Servo.h`, PCA9685, ESP32 LEDC, RP2040/Servo2040 PIO, and ROS2.

---

## Acknowledgements & Provenance

HexaGrav is an original, clean-room MIT-licensed software library authored from first principles (`SPDX-License-Identifier: MIT`; see [NOTICE](NOTICE) and [LICENSE](LICENSE)). Conceptual insights in voltage-sag electrical budgeting and microcontroller multi-gait ergonomics draw from prior open-source robotics prototyping while containing zero copied third-party code or hardware-specific files.

---

## Community, Security & Roadmap

- [Contributing Guide](CONTRIBUTING.md) & [10 Curated Good First Issues](docs/GOOD_FIRST_ISSUES.md)
- [Architecture Overview](docs/ARCHITECTURE.md) · [Mathematical Derivations](docs/MATH_MODEL.md) · [Planetary Applications](docs/PLANETARY_APPLICATIONS.md)
- [Governance](GOVERNANCE.md) · [Code of Conduct](CODE_OF_CONDUCT.md) · [Security Policy](SECURITY.md)

### Milestones

- **v1.1**: Native IMU complementary filter utility & dynamic ZMP stability margin telemetry helper.
- **v1.2**: Automated multi-board PlatformIO CI matrix (ESP32-S3, RP2040, STM32) + hardware-in-the-loop timing logs.
- **v2.0**: Whole-body force-distribution QP/least-squares optimizer (fixed static workspace) & official Arduino Library Manager, PlatformIO Registry, and PyPI package publishing.
