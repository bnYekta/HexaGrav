// SPDX-License-Identifier: MIT
// Copyright (c) 2026 bnYekta

#ifndef HEXAGRAV_SERVO_ADAPTER_H_
#define HEXAGRAV_SERVO_ADAPTER_H_

#include "HexaGravConfig.h"
#include "GravityComp.h"

namespace hexagrav {

/**
 * @brief C-compatible callback signature for binding external servo/PWM/bus drivers.
 */
typedef Status (*ServoDriverCallback)(uint8_t legIndex,
                                      uint8_t jointIndex,
                                      float targetAngleRad,
                                      float torqueFeedforwardNm,
                                      float estimatedCurrentA,
                                      void* userContext);

/**
 * @brief Callback function pointer for reading external angle sensors on 360-deg servos.
 */
typedef bool (*AngleFeedbackCallback)(uint8_t legIndex,
                                      uint8_t jointIndex,
                                      float* outMeasuredAngleRad,
                                      void* userContext);

/**
 * @brief Pure abstract adapter interface bridging HexaGrav outputs to hardware peripherals.
 */
class IServoAdapter {
 public:
  virtual ~IServoAdapter() {}

  virtual Status writeJoint(uint8_t legIndex,
                            uint8_t jointIndex,
                            float targetAngleRad,
                            float torqueFeedforwardNm,
                            float estimatedCurrentA) = 0;

  /**
   * @brief Command immediate safe stop across all joints (e.g. neutral 1500 us or torque disable).
   */
  virtual void emergencyStop() = 0;
};

/**
 * @brief Hardware-agnostic adapter wrapping a plain C callback function.
 */
class CallbackServoAdapter : public IServoAdapter {
 public:
  CallbackServoAdapter(ServoDriverCallback writeFn = nullptr,
                       void* context = nullptr);

  Status writeJoint(uint8_t legIndex,
                    uint8_t jointIndex,
                    float targetAngleRad,
                    float torqueFeedforwardNm,
                    float estimatedCurrentA) override;

  void emergencyStop() override;

  bool isStopped() const { return stopped_; }
  void arm() { stopped_ = false; }

 private:
  ServoDriverCallback writeFn_;
  void* context_;
  bool stopped_;
};

/**
 * @brief Calibration parameters for mapping radians to standard positional PWM servos.
 */
struct PositionalServoConfig {
  float minAngleRad;
  float maxAngleRad;
  float centerAngleRad;
  float trimRad;
  uint16_t minPulseUs;
  uint16_t maxPulseUs;
  float servoStiffnessNmPerRad;
  float maxSagCompensationRad;
  bool inverted;

  constexpr PositionalServoConfig()
      : minAngleRad(-kPi * 0.5f),
        maxAngleRad(kPi * 0.5f),
        centerAngleRad(0.0f),
        trimRad(0.0f),
        minPulseUs(500U),
        maxPulseUs(2500U),
        servoStiffnessNmPerRad(18.0f),
        maxSagCompensationRad(0.14f),
        inverted(false) {}
};

/**
 * @brief Reusable radian-to-pulse/duty mapper with gravity-sag feedforward compensation.
 */
class PositionalServoMapper {
 public:
  struct OutputCommand {
    float compensatedAngleRad;
    float normalizedUnit;  // [0.0f .. 1.0f]
    float pulseUs;
    bool clamped;
  };

  static OutputCommand mapAngle(float targetAngleRad,
                                float torqueFeedforwardNm,
                                const PositionalServoConfig& cfg);
};

/**
 * @brief Tuning configuration for 360-degree continuous-rotation servos with external encoder/pot.
 */
struct Continuous360ServoConfig {
  uint16_t stopPulseUs;
  uint16_t minPulseUs;
  uint16_t maxPulseUs;
  uint16_t deadbandHalfUs;   // Pulse width band around stopPulseUs required to overcome stiction.
  float kpVelPerRad;         // Proportional normalized speed per radian of shortest-arc error.
  float kiVelPerRadSec;      // Integral bias gain for steady load torque.
  float kdVelPerRadPerSec;   // Velocity damping gain.
  float maxIntegralWindup;   // Maximum normalized integral term [-limit, +limit].
  float torqueFeedforwardGainPerNm;
  float errorToleranceRad;   // Stop commanding velocity inside tolerance window.

  constexpr Continuous360ServoConfig()
      : stopPulseUs(1500U),
        minPulseUs(1000U),
        maxPulseUs(2000U),
        deadbandHalfUs(24U),
        kpVelPerRad(1.8f),
        kiVelPerRadSec(0.25f),
        kdVelPerRadPerSec(0.08f),
        maxIntegralWindup(0.25f),
        torqueFeedforwardGainPerNm(0.12f),
        errorToleranceRad(0.02f) {}
};

/**
 * @brief Closed-loop controller converting joint angle targets + feedback into 360-deg speed PWM.
 */
class Continuous360ServoMapper {
 public:
  struct OutputCommand {
    float normalizedSpeed;  // [-1.0f .. +1.0f], 0.0f on neutral/fault
    float pulseUs;
    float wrappedErrorRad;
    bool withinTolerance;
    bool faultStop;
  };

  Continuous360ServoMapper();

  void reset();

  OutputCommand computeStep(float targetAngleRad,
                            float measuredAngleRad,
                            bool feedbackValid,
                            float torqueFeedforwardNm,
                            float dtSec,
                            const Continuous360ServoConfig& cfg);

 private:
  float integralTerm_;
  float prevErrorRad_;
  bool hasPrevError_;
};

}  // namespace hexagrav

#endif  // HEXAGRAV_SERVO_ADAPTER_H_
