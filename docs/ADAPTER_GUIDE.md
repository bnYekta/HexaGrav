# Servo Adapter & Ecosystem Integration Guide

HexaGrav deliberately excludes hardware pin numbers, peripheral SDK headers, and board-specific bus drivers from `src/`. You bind HexaGrav to your servos or simulation engine using either `IServoAdapter` or `CallbackServoAdapter`.

---

## 1. Arduino `Servo.h` / ESP32 LEDC PWM Binding (Positional Servos)

Pass your board's timer/pin write routine through `ServoDriverCallback` and let `PositionalServoMapper` compute microseconds and gravity-sag compensation:

```cpp
#include <HexaGrav.h>
#include <Servo.h>

extern Servo gBoardServos[6][3];
hexagrav::PositionalServoConfig gServoCfg[6][3];

hexagrav::Status myArduinoWrite(uint8_t leg,
                                uint8_t joint,
                                float targetRad,
                                float torqueNm,
                                float estCurrentA,
                                void* ctx) {
  (void)estCurrentA;
  (void)ctx;
  auto cmd = hexagrav::PositionalServoMapper::mapAngle(
      targetRad, torqueNm, gServoCfg[leg][joint]);
  gBoardServos[leg][joint].writeMicroseconds(static_cast<int>(cmd.pulseUs));
  return hexagrav::Status::Ok;
}
```

## 2. PCA9685 16-Channel I2C PWM Driver Binding

Convert `cmd.pulseUs` cleanly into 12-bit PCA9685 off-tick counts (`4096` ticks at $50\text{ Hz} = 20{,}000\;\mu\text{s}$):

```cpp
const uint16_t tick = static_cast<uint16_t>((cmd.pulseUs * 4096.0f) / 20000.0f);
pca9685Driver.setPWM(channel, 0U, tick);
```

Run `PowerBudget::recommendStartupBatchSize(expectedSurgePerServoA, maxStartupCurrentA)` in `setup()` to stagger servo attachment across startup intervals so 18 simultaneous inrush spikes do not drop your 5V–6V BEC below brownout cutoff.

## 3. 360-Degree Continuous-Rotation Servo Binding (Closed Loop)

360-degree continuous servos interpret PWM pulse widths around `1500 us` as **angular velocity** rather than target angle. Without an external feedback sensor (potentiometer, AS5600 magnetic encoder, or joint potentiometer), position control drifts irreversibly.

Use `Continuous360ServoMapper` with an `AngleFeedbackCallback`:

```cpp
hexagrav::Continuous360ServoMapper g360[18];
hexagrav::Continuous360ServoConfig g360Cfg;

void updateContinuousJoint(uint8_t leg, uint8_t joint, float targetRad,
                           float torqueNm, float dtSec,
                           hexagrav::AngleFeedbackCallback readSensorFn, void* ctx) {
  float measuredRad = 0.0f;
  const bool valid = readSensorFn(leg, joint, &measuredRad, ctx);
  const auto out = g360[leg * 3U + joint].computeStep(
      targetRad, measuredRad, valid, torqueNm, dtSec, g360Cfg);

  writeServoMicroseconds(leg, joint, static_cast<uint16_t>(out.pulseUs));
}
```

If `valid == false` (disconnected sensor / I2C timeout / out-of-range ADC), `out.faultStop` immediately becomes `true` and `out.pulseUs` snaps to exact `stopPulseUs` to prevent continuous spin runaway.

## 4. RP2040 / Servo2040 PIO, Serial Bus Servos, ROS2 & Simulators

- **Smart Serial Servos (Feetech STS/SCS, Dynamixel)**: Subclass `IServoAdapter` to convert `targetAngleRad` into bus ticks while mapping `PowerBudget::evaluate` limits into hardware current/torque registers (`Goal Current` / `Torque Limit`).
- **ROS2 (`ros2_control`) / MuJoCo / PyBullet**: Link `HexaGrav::hexagrav` via `CMakeLists.txt` (`find_package(HexaGrav CONFIG REQUIRED)`), generate desired joint angles + torque feedforward inside your `write()` controller hook, or run `hexagrav_sim` in Python alongside MuJoCo / Webots validation scripts.
