#if !defined(BBSERVOAXIS_H)
#define BBSERVOAXIS_H

// Generic servo interface: a ServoFactory owns the hardware (a serial bus, a PWM chip, the simulation)
// and creates ServoAxis objects for it. All values are in joint degrees, after offset, inversion and
// reduction. Setters never block: they mark a value dirty, and the factory's step() writes it. Getters
// return what the last step() read. Servos that can't do something in hardware get it in software
// (profile velocity / acceleration) or say so through caps(), a NaN getter or RES_SUBSYS_HW_DEPENDENCY_MISSING.
//
// Not to be confused with bb::Servos (BBServos.h), the older Dynamixel-only subsystem.

#include "BBError.h"
#include <stdint.h>
#include <math.h>
#include <vector>

namespace bb {

enum ServoCaps {
  SERVO_CAP_POS_FEEDBACK  = 1<<0,  // present() is measured, not the commanded trajectory
  SERVO_CAP_SPEED_FEEDBACK= 1<<1,
  SERVO_CAP_LOAD          = 1<<2,
  SERVO_CAP_TEMPERATURE   = 1<<3,
  SERVO_CAP_VOLTAGE       = 1<<4,
  SERVO_CAP_CURRENT       = 1<<5,
  SERVO_CAP_HW_PROFILE    = 1<<6,  // profile velocity and acceleration run in the servo
  SERVO_CAP_HW_VELOCITY   = 1<<7,  // the servo limits velocity itself (no acceleration)
  SERVO_CAP_MODE_VELOCITY = 1<<8,  // continuous rotation at a set speed
  SERVO_CAP_TORQUE_OFF    = 1<<9,  // setTorque(false) makes it limp (PWM: pulses stop, servo-dependent)
  SERVO_CAP_TORQUE_LIMIT  = 1<<10, // setTorqueLimit() works
  SERVO_CAP_MOVING_FLAG   = 1<<11, // isMoving() is reported by the servo
  SERVO_CAP_FEEDBACK_LIMP = 1<<12  // present() keeps being measured with torque off
};

enum ServoMode {
  SERVO_MODE_POSITION = 0,
  SERVO_MODE_VELOCITY = 1
};

// Trapezoidal motion limiter, used for servos without a hardware profile.
// maxVel / maxAcc <= 0 mean unlimited.
class ServoTrajectory {
public:
  ServoTrajectory(): pos_(0), vel_(0), goal_(0), maxVel_(0), maxAcc_(0) {}
  void reset(float pos) { pos_ = goal_ = pos; vel_ = 0; }
  void setGoal(float goal) { goal_ = goal; }
  void setLimits(float maxVel, float maxAcc) { maxVel_ = maxVel; maxAcc_ = maxAcc; }
  void step(float dt);
  float pos() const { return pos_; }
  float vel() const { return vel_; }
  float goal() const { return goal_; }
  bool done() const { return pos_ == goal_ && vel_ == 0; }
protected:
  float pos_, vel_, goal_, maxVel_, maxAcc_;
};

class ServoFactory;
class ServoBusSetup;

class ServoAxis {
public:
  virtual ~ServoAxis() {}

  uint8_t id() const { return id_; }
  ServoFactory& factory() { return factory_; }
  virtual uint16_t caps() const = 0;
  bool can(ServoCaps c) const { return (caps() & c) != 0; }

  // --- configuration. Joint = (servo - offset) / reduction, negated if inverted. ---
  void setOffset(float servoDeg) { offset_ = servoDeg; }
  float offset() const { return offset_; }
  void setInverted(bool inv) { inverted_ = inv; }
  bool inverted() const { return inverted_; }
  void setReduction(float r) { if(r != 0) reduction_ = r; }  // servo degrees per joint degree
  float reduction() const { return reduction_; }
  void setRange(float minDeg, float maxDeg);                  // joint degrees
  float rangeMin() const { return min_; }
  float rangeMax() const { return max_; }

  // --- commands (written by the factory's next step()) ---
  Result setGoal(float deg);
  Result setGoal(float deg, float maxVel, float maxAcc);
  void setProfile(float maxVel, float maxAcc);   // deg/s, deg/s^2 at the joint; <= 0 = unlimited
  float profileVel() const { return profVel_; }
  float profileAcc() const { return profAcc_; }
  virtual Result setMode(ServoMode m);
  ServoMode mode() const { return mode_; }
  virtual Result setGoalVelocity(float degPerS);
  virtual Result setTorque(bool on);
  bool torque() const { return torque_; }
  virtual Result setTorqueLimit(float share);    // 0..1 of the servo's maximum
  float torqueLimit() const { return torqueLimit_; }

  // --- state from the last step(); never blocks ---
  float goal() const { return goal_; }
  float commanded() const;                // where the servo is told to be now (trajectory or goal)
  float present() const;                  // measured, or the trajectory without POS_FEEDBACK
  bool presentIsEstimated() const { return !can(SERVO_CAP_POS_FEEDBACK); }
  float presentVelocity() const;          // deg/s
  virtual float load() const { return NAN; }        // -1..1, share of the maximum
  virtual float temperature() const { return NAN; } // deg C
  virtual float voltage() const { return NAN; }     // V
  virtual float current() const { return NAN; }     // A
  virtual bool isMoving() const;

  // --- health ---
  bool available() const { return available_; }
  unsigned failedReads() const { return failedReads_; }
  unsigned failedWrites() const { return failedWrites_; }
  uint32_t lastUpdateMs() const { return lastUpdateMs_; }

  // --- conversions between joint and servo degrees ---
  float jointToServo(float joint) const { return (inverted_ ? -joint : joint) * reduction_ + offset_; }
  float servoToJoint(float servo) const { float j = (servo - offset_) / reduction_; return inverted_ ? -j : j; }
  float jointRateToServo(float r) const { return r * (reduction_ < 0 ? -reduction_ : reduction_); }
  float servoRateToJoint(float r, bool signedRate) const;

protected:
  friend class ServoFactory;
  ServoAxis(ServoFactory& f, uint8_t id);

  // Called by ServoFactory::step() before the factory's own write.
  virtual void stepTrajectory(float dt);
  // Servo degrees measured by the hardware, set by the factory after a read.
  void setMeasured(float servoDeg, float servoDegPerS, bool haveSpeed);
  void markRead(bool ok, uint32_t nowMs);
  void markWrite(bool ok);

  ServoFactory& factory_;
  uint8_t id_;
  float offset_, reduction_, min_, max_;
  bool inverted_;
  ServoMode mode_;
  float goal_, profVel_, profAcc_, goalVel_, torqueLimit_;
  bool torque_;
  ServoTrajectory traj_;
  bool trajInit_;
  float measured_, measuredVel_;        // joint units
  bool haveMeasured_, haveMeasuredVel_;
  bool goalDirty_, profileDirty_, torqueDirty_, torqueLimitDirty_, modeDirty_;
  bool available_;
  unsigned failedReads_, failedWrites_, consecutiveFailures_;
  uint32_t lastUpdateMs_;
};

class ServoFactory {
public:
  virtual ~ServoFactory();
  virtual const char* name() const = 0;
  virtual Result begin() { return RES_OK; }
  // Call once per control cycle. Runs the software trajectories, then writes and reads the hardware.
  // step() measures the time since the last call with micros(); step(dt) takes it from the caller
  // (simulation, host tests).
  Result step();
  Result step(float dt);
  size_t numServos() const { return servos_.size(); }
  ServoAxis* servo(size_t i) { return i < servos_.size() ? servos_[i] : nullptr; }
  ServoAxis* servoWithID(uint8_t id);
  // Deletes the servo object (e.g. after its ID was changed in setup). Pointers to it become invalid.
  bool removeServo(uint8_t id);
  unsigned failedTransfers() const { return failedTransfers_; }
  // Setup functions (scan, IDs, baud rates), or nullptr if the bus has none. See BBServoBusSetup.h.
  virtual ServoBusSetup* setup() { return nullptr; }
  // True while the setup functions have the bus; step() does nothing then.
  virtual bool paused() const { return false; }
  // Consecutive failed reads after which a servo counts as unavailable.
  void setFailureLimit(unsigned n) { failureLimit_ = n; }
  unsigned failureLimit() const { return failureLimit_; }

protected:
  ServoFactory(): lastStepUs_(0), haveStep_(false), failedTransfers_(0), failureLimit_(3) {}
  ServoAxis* addServo(ServoAxis* s);  // takes ownership; refuses duplicate IDs
  virtual Result stepHardware(float dt) = 0;
  std::vector<ServoAxis*> servos_;
  unsigned long lastStepUs_;
  bool haveStep_;
  unsigned failedTransfers_, failureLimit_;
};

}

#endif // BBSERVOAXIS_H
