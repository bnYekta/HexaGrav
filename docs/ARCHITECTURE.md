# HexaGrav Architecture

## Layered Control & Determinism Model

**HexaGrav** separates deterministic math, planetary environment modeling, and safety supervision from board-specific servo hardware. Every runtime module inside `src/` operates solely on caller-owned value types (`HexapodConfig`, `JointAngles`, `HexapodFootTargets`, `PowerBudgetReport`), eliminating dynamic heap allocation and board SDK coupling.

```mermaid
flowchart TB
    CMD["Command & Attitude Input<br/>GaitCommand + Body Pitch/Roll"] --> GAIT["GaitEngine + MotionProfile<br/>Tripod / Wave / Ripple + C2 Easing"]
    CFG["Caller Config<br/>HexapodConfig + EnvironmentConfig (Earth/Moon/Mars/Europa/Ceres)"] --> GAIT
    CFG --> IK
    CFG --> GRAV
    CFG --> PWR
    CFG --> SAFE

    GAIT -->|Foot Targets in Body Frame| IK["Kinematics<br/>Closed-Form 3-DOF IK/FK + Reach Clamping + 3x3 Jacobian"]
    IK -->|Joint Angles + Manipulability| GRAV["GravityComp<br/>Static Link + J^T * F Stance Torque Estimation"]
    GRAV -->|Joint Torques| PWR["PowerBudget<br/>Current Draw + Voltage Sag + Brownout Risk"]

    IK --> SAFE["SafetyGuard<br/>NaN Firewall + Joint/Vel/Accel Limits + Power Throttle"]
    PWR -->|Torque Scale| SAFE
    GRAV -->|Feedforward Torque| ADAP

    SAFE -->|Safe Joint Angles| ADAP["IServoAdapter / CallbackServoAdapter<br/>PositionalServoMapper or Continuous360ServoMapper"]
    ADAP --> HW["User Hardware Driver<br/>Servo.h / PCA9685 / ESP32 LEDC / RP2040 PIO / Sim"]
```

## Runtime Memory & Execution Guarantees

1. **Zero Heap Allocation**: None of the classes or functions in `src/` call `malloc`, `calloc`, `realloc`, `new`, `delete`, or use heap-backed strings (`std::string`, Arduino `String`) or dynamic containers (`std::vector`).
2. **Fixed-Size Stack Discipline**: State objects (`GaitEngine`, `SafetyGuard`, `Continuous360ServoMapper`, `MotionSmoother1D`, `LowPassFilter`) occupy fixed static memory sizes known at compile time (`sizeof(...)`, measured directly by `tests/bench_mcu_footprint.cpp`).
3. **Zero Blocking Delays**: No `delay()`, `sleep()`, or spin-waiting exists anywhere in core modules. Gait integration and rate limiters accept explicit timestep `dtSec` from the user's scheduler or microsecond timer.
4. **Singularity & Non-Finite Isolation**: Every input crossing `Kinematics`, `GravityComp`, `PowerBudget`, `SafetyGuard`, or `ServoAdapter` passes finiteness verification (`std::isfinite`). Unreachable foot coordinates project cleanly onto `[minReach, maxReach]` while flagging `workspaceClamped = true`. Non-finite commands into `SafetyGuard` latch `faultLatched` and hold the previous safe pose until explicitly cleared.
5. **Hardware Abstraction Boundary**: `IServoAdapter` and `CallbackServoAdapter` expose uniform per-joint dispatch (`legIndex`, `jointIndex`, `targetAngleRad`, `torqueFeedforwardNm`, `estimatedCurrentA`), decoupled from timers, registers, I2C buses, and UART ports.
