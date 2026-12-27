#if !defined(BBSIMSERVOS_H)
#define BBSIMSERVOS_H

// Simulated servos for host tests and the simulator. Each servo has a "physical" position that follows
// its command with a speed limit and a first-order lag, can be pushed by an external torque (yields
// when the push exceeds its torque limit, or always when limp), and can be taken offline to test
// failure handling. The capability set is configurable, so the same model stands in for a PWM servo,
// an SC09 or an ST3215.

#include "BBServoAxis.h"

namespace bb {

class SimServoFactory;

class SimServo: public ServoAxis {
public:
  uint16_t caps() const override { return caps_; }
  void setCaps(uint16_t c) { caps_ = c; }

  float load() const override { return can(SERVO_CAP_LOAD) ? load_ : NAN; }
  float temperature() const override { return can(SERVO_CAP_TEMPERATURE) ? temperature_ : NAN; }
  float voltage() const override { return can(SERVO_CAP_VOLTAGE) ? voltage_ : NAN; }
  float current() const override { return can(SERVO_CAP_CURRENT) ? fabsf(load_) * stallCurrent_ : NAN; }

  // --- simulation side (servo degrees) ---
  float physical() const { return phys_; }
  void setPhysical(float servoDeg) { phys_ = servoDeg; }
  void setMaxSpeed(float servoDegPerS) { maxSpeed_ = servoDegPerS; }
  void setLag(float tau) { tau_ = tau; }
  // External torque as a share of the servo's maximum torque, positive pushes towards + servo degrees.
  void setExternalTorque(float share) { ext_ = share; }
  // How fast the servo gives way per share of excess torque (servo deg/s).
  void setYieldRate(float degPerSPerShare) { yieldRate_ = degPerSPerShare; }
  void setTemperature(float t) { temperature_ = t; }
  void setVoltage(float v) { voltage_ = v; }
  void setOnline(bool on) { online_ = on; }
  bool online() const { return online_; }
  // Measurement noise (servo degrees, uniform +-).
  void setNoise(float deg) { noise_ = deg; }

protected:
  friend class SimServoFactory;
  SimServo(ServoFactory& f, uint8_t id, uint16_t caps);
  void simulate(float dt);

  uint16_t caps_;
  float phys_, physVel_, maxSpeed_, tau_, ext_, yieldRate_, load_, temperature_, voltage_, stallCurrent_, noise_;
  ServoTrajectory hwProfile_;   // the profile the "servo firmware" runs when it has SERVO_CAP_HW_PROFILE
  bool hwInit_, online_;
  uint32_t rng_;
};

class SimServoFactory: public ServoFactory {
public:
  static const uint16_t CAPS_PWM = SERVO_CAP_TORQUE_OFF;
  static const uint16_t CAPS_SC = SERVO_CAP_POS_FEEDBACK | SERVO_CAP_SPEED_FEEDBACK | SERVO_CAP_LOAD |
    SERVO_CAP_TEMPERATURE | SERVO_CAP_VOLTAGE | SERVO_CAP_HW_VELOCITY | SERVO_CAP_TORQUE_OFF |
    SERVO_CAP_MOVING_FLAG | SERVO_CAP_FEEDBACK_LIMP;
  static const uint16_t CAPS_STS = CAPS_SC | SERVO_CAP_CURRENT | SERVO_CAP_HW_PROFILE |
    SERVO_CAP_MODE_VELOCITY | SERVO_CAP_TORQUE_LIMIT;

  SimServoFactory() {}
  const char* name() const override { return "sim"; }
  SimServo* create(uint8_t id, uint16_t caps = CAPS_STS);
  SimServo* simServo(size_t i) { return static_cast<SimServo*>(servo(i)); }

protected:
  Result stepHardware(float dt) override;
};

}

#endif // BBSIMSERVOS_H
