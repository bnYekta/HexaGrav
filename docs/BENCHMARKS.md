# Benchmarks & Deterministic Memory Footprint

All numbers below were measured directly from compiling and running **HexaGrav v1.0.0** in this workspace. Host timing measurements reflect host-workstation execution speed and are explicitly labeled as **host benchmarks**—never microcontroller cycle counts. Flash/SRAM figures come directly from real microcontroller cross-compilation via `arduino-cli 1.5.1`.

---

## 1. Static Memory & Struct Footprint (Host x86_64 C++17 Build)

Measured via `tests/bench_mcu_footprint.cpp` compiled with `Clang 22.1.8` (`ziglang 0.17.1`, `-O3` Release, `-Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow`):

| Type / State Object | `sizeof(...)` (Bytes) | Dynamic Heap Used |
| --- | ---: | ---: |
| `hexagrav::Vec3` | 12 B | 0 B |
| `hexagrav::JointAngles` | 12 B | 0 B |
| `hexagrav::JointTorques` | 12 B | 0 B |
| `hexagrav::Continuous360ServoMapper` | 12 B | 0 B |
| `hexagrav::IkResult` | 28 B | 0 B |
| `hexagrav::GaitEngine` | 28 B | 0 B |
| `hexagrav::PowerBudgetReport` | 44 B | 0 B |
| `hexagrav::FkResult` | 52 B | 0 B |
| `hexagrav::GravityCompResult` | 84 B | 0 B |
| `hexagrav::HexapodFootTargets` | 84 B | 0 B |
| `hexagrav::SafetyGuard` | 148 B | 0 B |
| `hexagrav::HexapodConfig` | 272 B | 0 B |

Static analysis confirms **0 heap allocations** (`malloc`, `calloc`, `realloc`, `free`, `new`, `delete`, `std::string`, `String` absent across `src/`).

---

## 2. Canonical Host Control-Loop Throughput

- **Host CPU**: AMD Ryzen 7 9850X3D 8-Core Processor (Windows x86_64)
- **Compiler**: Clang 22.1.8 (`-O3` Release CMake build, `-std=c++17`)
- **Benchmark Workload** (`bench_mcu_footprint`): `50,000` sustained closed-loop iterations driving a full 18-DOF Tripod tick (`GaitEngine::update` + 6× `Kinematics::inverseKinematicsBody` + `GravityComp::estimateHexapodTorques` + `PowerBudget::evaluate` + `SafetyGuard::enforce`) and `200,000` iterations of single-leg `inverseKinematicsLocal` + `computeJacobianLocal`.

| Routine | Mean Host Latency |
| --- | ---: |
| Single-leg Closed-Form IK + 3×3 Analytical Jacobian | **45.8 ns** (`0.046 µs`) |
| Full 18-DOF Tripod Control Tick (Gait + 6×IK + GravityComp + Power + Safety) | **792.5 ns** (`0.792 µs`) |

---

## 3. Microcontroller Flash & Global SRAM Usage (`arduino-cli 1.5.1`)

Measured directly by compiling all five unmodified `examples/*.ino` sketches against real board cores:

### Arduino Mega 2560 (`arduino:avr:mega`, core `1.8.8`, ATmega2560 253,952 B Flash / 8,192 B SRAM)

| Example Sketch | Program Flash Used | Global SRAM Used |
| --- | ---: | ---: |
| `01_SingleLeg_IK` | 9,310 B (`3%`) | 320 B (`3%`) |
| `02_GravityComp_TorqueEstimate` | 14,596 B (`5%`) | 296 B (`3%`) |
| `03_Hexapod_TripodGait_Demo` *(Full 18-DOF Pipeline)* | 23,942 B (`9%`) | 847 B (`10%`) |
| `04_Planetary_Gravity_Comparison` | 15,728 B (`6%`) | 356 B (`4%`) |
| `05_Continuous360Servo_Adapter` | 5,658 B (`2%`) | 249 B (`3%`) |

### ESP32-S3 (`esp32:esp32:esp32s3`, core `2.0.17`, 1,310,720 B Flash / 327,680 B SRAM)

| Example Sketch | Program Flash Used | Global SRAM Used |
| --- | ---: | ---: |
| `01_SingleLeg_IK` | 268,029 B (`20%`) | 18,372 B (`5%`) |
| `02_GravityComp_TorqueEstimate` | 270,641 B (`20%`) | 18,372 B (`5%`) |
| `03_Hexapod_TripodGait_Demo` *(Full 18-DOF Pipeline + Arduino Core)* | 275,265 B (`21%`) | 18,836 B (`5%`) |
| `04_Planetary_Gravity_Comparison` | 270,533 B (`20%`) | 18,372 B (`5%`) |
| `05_Continuous360Servo_Adapter` | 261,053 B (`19%`) | 18,420 B (`5%`) |

---

## 4. Planetary Gravity Scaling Verification (`hexagrav-sim` & `test_gravity_and_power`)

Output from `hexagrav-sim compare-planets` on the generic default reference geometry (`bodyMassKg = 1.45 kg`, `payloadMassKg = 0.25 kg`, `nominalStandHeightM = 0.105 m`, `nominalStanceRadiusM = 0.140 m`, 3-leg Tripod stance):

| Planet / Body | Surface Gravity ($m/s^2$) | Peak Stance Femur Torque ($N \cdot m$) | Estimated 18-Servo Bus Current ($A$) | Estimated Bus Voltage ($V$) |
| --- | ---: | ---: | ---: | ---: |
| Ceres | `0.280` | `0.0130` | `1.71` | `5.90` |
| Europa | `1.315` | `0.0609` | `1.92` | `5.88` |
| Moon | `1.625` | `0.0753` | `1.99` | `5.88` |
| Mars | `3.721` | `0.1724` | `2.42` | `5.85` |
| Earth | `9.807` | `0.4543` | `3.67` | `5.78` |
