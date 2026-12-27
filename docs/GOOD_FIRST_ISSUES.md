# Good First Issues

Welcome! The curated issues below are intentionally scoped so new contributors can make meaningful, self-contained improvements to **HexaGrav** without needing physical hexapod hardware.

1. **Add `std::chrono`-independent Arduino `micros()` rollover-safe delta helper example** (`examples/`)  
   Expand `examples/03_Hexapod_TripodGait_Demo` comments/helpers showing safe unsigned subtraction across the 71-minute `micros()` wraparound.

2. **Add Damping/Compliance Parameter Validation Helper in `HexaGravConfig.h`** (`src/`, `tests/`)  
   Create a small `validateConfig(const HexapodConfig&)` function returning `Status::InvalidConfig` if mass, torque constant, or joint bounds contain negative/inverted values, plus corresponding unit tests.

3. **Add Asymmetric Swing/Stance Duty Support to `MotionProfile` / `GaitEngine`** (`src/`, `tests/`)  
   Expose a helper or optional `GaitCommand` override allowing researchers to sweep continuous duty factor $\beta \in [0.5, 0.9]$ beyond fixed Tripod/Ripple/Wave presets.

4. **Add Slope-Angle Inclined Walking Example (`examples/` & `python/`)**  
   Demonstrate dynamic `bodyPitchRad` & `bodyRollRad` leveling on a simulated $30^\circ$ incline using `GravityComp` and `GaitEngine`.

5. **Expand `hexagrav-sim` Workspace Sweep SVG Visualization** (`python/`)  
   Add an optional 2D R-Z reachable envelope heatmap SVG export to `hexagrav-sim sweep-workspace --svg workspace.svg`.

6. **Document PCA9685 + External I2C Current Sensor (`INA219`/`INA226`) Feedback Pattern** (`docs/ADAPTER_GUIDE.md`)  
   Write a hardware-agnostic example adapter showing how real bus voltage measurements can dynamically update `ActuatorPowerConfig::nominalBusVoltageV`.

7. **Add PlatformIO Multi-Board CI Job** (`.github/workflows/ci.yml`)  
   Test compiling `examples/` for ESP32-S3, RP2040, and STM32 boards using PlatformIO Core alongside the existing `arduino:avr:mega` build check.

8. **Add Property-Based / Grid Differential Test Comparing C++ and Python Outputs** (`tests/`, `python/tests/`)  
   Create a shared deterministic JSON/CSV test vector generator verifying `float32` vs `float64` agreement under `< 1e-4` tolerance across all planetary presets.

9. **Improve 360-Degree Servo Velocity Anti-Stiction Feedforward Characterization** (`src/ServoAdapter.cpp`, `tests/`)  
   Add configurable piecewise deadband breakaway compensation for asymmetric bidirectional continuous-rotation servos.

10. **Add Doxygen CI Docs Preview Artifact Generation** (`.github/workflows/ci.yml`, `Doxyfile`)  
    Verify zero Doxygen warnings cleanly in pull requests using the included `Doxyfile`.
