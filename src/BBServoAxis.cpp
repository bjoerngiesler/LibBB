#include "BBServoAxis.h"
#include <Arduino.h>

using namespace bb;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void ServoTrajectory::step(float dt) {
  if(dt <= 0) return;
  float err = goal_ - pos_;
  if(maxVel_ <= 0 && maxAcc_ <= 0) { pos_ = goal_; vel_ = 0; return; }

  // Velocity we'd like to have now: towards the goal, capped by maxVel and by the speed
  // from which we can still brake to a stop at the goal.
  float vWant = err;
  float aerr = err < 0 ? -err : err;
  float vCap = maxVel_ > 0 ? maxVel_ : 1e9f;
  if(maxAcc_ > 0) {
    // Braking distance with discrete steps: v^2/(2a) + v*dt/2, solved for v.
    float adt = maxAcc_ * dt;
    float vBrake = sqrtf(2.0f * maxAcc_ * aerr + 0.25f * adt * adt) - 0.5f * adt;
    if(vBrake < vCap) vCap = vBrake;
  } else {
    // no acceleration limit: go at maxVel, but don't overshoot in this step
    float vStep = aerr / dt;
    if(vStep < vCap) vCap = vStep;
  }
  vWant = err < 0 ? -vCap : vCap;

  if(maxAcc_ > 0) {
    float dv = maxAcc_ * dt;
    if(vWant > vel_ + dv) vel_ += dv;
    else if(vWant < vel_ - dv) vel_ -= dv;
    else vel_ = vWant;
  } else {
    vel_ = vWant;
  }

  float newPos = pos_ + vel_ * dt;
  // Arrived (or would cross the goal): snap.
  // Arrived, or would cross the goal: snap. The braking curve keeps the speed here at about maxAcc*dt.
  if((err > 0 && newPos >= goal_) || (err < 0 && newPos <= goal_) || err == 0) { pos_ = goal_; vel_ = 0; return; }
  pos_ = newPos;
}

ServoAxis::ServoAxis(ServoFactory& f, uint8_t id):
  factory_(f), id_(id), offset_(0), reduction_(1), min_(-180), max_(180), inverted_(false),
  mode_(SERVO_MODE_POSITION), goal_(0), profVel_(0), profAcc_(0), goalVel_(0), torqueLimit_(1),
  torque_(true), trajInit_(false), measured_(0), measuredVel_(0), haveMeasured_(false), haveMeasuredVel_(false),
  goalDirty_(false), profileDirty_(true), torqueDirty_(false), torqueLimitDirty_(false), modeDirty_(false),
  available_(false), failedReads_(0), failedWrites_(0), consecutiveFailures_(0), lastUpdateMs_(0) {
}

void ServoAxis::setRange(float minDeg, float maxDeg) {
  if(minDeg > maxDeg) { float t = minDeg; minDeg = maxDeg; maxDeg = t; }
  min_ = minDeg; max_ = maxDeg;
  goal_ = clampf(goal_, min_, max_);
}

Result ServoAxis::setGoal(float deg) {
  if(isnan(deg)) return RES_CMD_INVALID_ARGUMENT;
  if(mode_ != SERVO_MODE_POSITION) return RES_SUBSYS_WRONG_MODE;
  goal_ = clampf(deg, min_, max_);
  goalDirty_ = true;
  return RES_OK;
}

Result ServoAxis::setGoal(float deg, float maxVel, float maxAcc) {
  setProfile(maxVel, maxAcc);
  return setGoal(deg);
}

void ServoAxis::setProfile(float maxVel, float maxAcc) {
  if(maxVel < 0) maxVel = 0;
  if(maxAcc < 0) maxAcc = 0;
  if(maxVel != profVel_ || maxAcc != profAcc_) {
    profVel_ = maxVel; profAcc_ = maxAcc;
    profileDirty_ = true;
  }
}

Result ServoAxis::setMode(ServoMode m) {
  if(m == SERVO_MODE_VELOCITY && !can(SERVO_CAP_MODE_VELOCITY)) return RES_SUBSYS_HW_DEPENDENCY_MISSING;
  if(m != mode_) {
    mode_ = m;
    modeDirty_ = true;
    goalVel_ = 0;
    if(m == SERVO_MODE_POSITION) { goal_ = clampf(present(), min_, max_); trajInit_ = false; goalDirty_ = true; }
  }
  return RES_OK;
}

Result ServoAxis::setGoalVelocity(float degPerS) {
  if(mode_ != SERVO_MODE_VELOCITY) return RES_SUBSYS_WRONG_MODE;
  goalVel_ = degPerS;
  goalDirty_ = true;
  return RES_OK;
}

Result ServoAxis::setTorque(bool on) {
  if(!on && !can(SERVO_CAP_TORQUE_OFF)) return RES_SUBSYS_HW_DEPENDENCY_MISSING;
  if(on != torque_) {
    torque_ = on;
    torqueDirty_ = true;
    if(on) {
      // Start from where the servo is, not from an old goal.
      if(haveMeasured_ && can(SERVO_CAP_FEEDBACK_LIMP)) goal_ = clampf(measured_, min_, max_);
      trajInit_ = false;
      goalDirty_ = true;
    }
  }
  return RES_OK;
}

Result ServoAxis::setTorqueLimit(float share) {
  if(!can(SERVO_CAP_TORQUE_LIMIT)) return RES_SUBSYS_HW_DEPENDENCY_MISSING;
  torqueLimit_ = clampf(share, 0, 1);
  torqueLimitDirty_ = true;
  return RES_OK;
}

float ServoAxis::commanded() const {
  if(mode_ != SERVO_MODE_POSITION || can(SERVO_CAP_HW_PROFILE)) return goal_;
  return trajInit_ ? traj_.pos() : goal_;
}

float ServoAxis::present() const {
  if(can(SERVO_CAP_POS_FEEDBACK) && haveMeasured_) return measured_;
  return commanded();
}

float ServoAxis::presentVelocity() const {
  if(haveMeasuredVel_) return measuredVel_;
  if(mode_ == SERVO_MODE_VELOCITY) return goalVel_;
  if(!can(SERVO_CAP_HW_PROFILE) && trajInit_) return traj_.vel();
  return NAN;
}

bool ServoAxis::isMoving() const {
  if(mode_ == SERVO_MODE_VELOCITY) return goalVel_ != 0;
  if(!can(SERVO_CAP_HW_PROFILE) && trajInit_ && !traj_.done()) return true;
  if(can(SERVO_CAP_POS_FEEDBACK) && haveMeasured_) return fabsf(goal_ - measured_) > 1.0f;
  return false;
}

float ServoAxis::servoRateToJoint(float r, bool signedRate) const {
  float j = r / reduction_;
  if(!signedRate) return j < 0 ? -j : j;
  return inverted_ ? -j : j;
}

void ServoAxis::stepTrajectory(float dt) {
  if(mode_ != SERVO_MODE_POSITION || can(SERVO_CAP_HW_PROFILE)) return;
  if(!torque_) {
    // Limp: follow the servo if we can see it, so re-enabling doesn't jump.
    if(haveMeasured_ && can(SERVO_CAP_FEEDBACK_LIMP)) { traj_.reset(measured_); trajInit_ = true; }
    return;
  }
  if(!trajInit_) {
    // A servo that reports its position: wait for the first reading. Starting now would start the trajectory
    // at the default goal 0, and setMeasured() would then no longer take the measured position as the goal,
    // so the servo would drive to the centre. Without feedback (PWM) goal_ is all there is.
    if(can(SERVO_CAP_POS_FEEDBACK) && !haveMeasured_) return;
    traj_.reset(haveMeasured_ && can(SERVO_CAP_POS_FEEDBACK) ? measured_ : goal_);
    trajInit_ = true;
  }
  traj_.setLimits(profVel_, profAcc_);
  traj_.setGoal(goal_);
  float before = traj_.pos();
  traj_.step(dt);
  if(traj_.pos() != before) goalDirty_ = true;
}

void ServoAxis::setMeasured(float servoDeg, float servoDegPerS, bool haveSpeed) {
  bool first = !haveMeasured_;
  measured_ = servoToJoint(servoDeg);
  haveMeasured_ = true;
  if(haveSpeed) { measuredVel_ = servoRateToJoint(servoDegPerS, true); haveMeasuredVel_ = true; }
  // First reading only: make the current position the goal, so nothing moves on its own. Later readings must
  // leave the goal alone: servos with a hardware profile never set trajInit_, and goalDirty_ is cleared once the
  // goal is sent, so without the first-reading test goal() would follow the measured position.
  if(first && !trajInit_ && !goalDirty_ && mode_ == SERVO_MODE_POSITION) {
    goal_ = clampf(measured_, min_, max_);
  }
}

void ServoAxis::markRead(bool ok, uint32_t nowMs) {
  if(ok) {
    consecutiveFailures_ = 0;
    available_ = true;
    lastUpdateMs_ = nowMs;
  } else {
    failedReads_++;
    consecutiveFailures_++;
    if(consecutiveFailures_ >= factory_.failureLimit()) available_ = false;
  }
}

void ServoAxis::markWrite(bool ok) {
  if(!ok) failedWrites_++;
}

ServoFactory::~ServoFactory() {
  for(ServoAxis* s: servos_) delete s;
}

ServoAxis* ServoFactory::servoWithID(uint8_t id) {
  for(ServoAxis* s: servos_) if(s->id() == id) return s;
  return nullptr;
}

bool ServoFactory::removeServo(uint8_t id) {
  for(size_t i = 0; i < servos_.size(); i++) {
    if(servos_[i]->id() != id) continue;
    delete servos_[i];
    servos_.erase(servos_.begin() + i);
    return true;
  }
  return false;
}

ServoAxis* ServoFactory::addServo(ServoAxis* s) {
  if(s == nullptr) return nullptr;
  if(servoWithID(s->id()) != nullptr) { delete s; return nullptr; }
  servos_.push_back(s);
  return s;
}

Result ServoFactory::step() {
  if(paused()) { haveStep_ = false; return RES_SUBSYS_WRONG_MODE; }
  unsigned long now = micros();
  float dt = 0;
  if(haveStep_) dt = (now - lastStepUs_) / 1e6f;
  if(dt > 0.1f) dt = 0.1f;   // after a stall, don't jump
  lastStepUs_ = now;
  haveStep_ = true;
  return step(dt);
}

Result ServoFactory::step(float dt) {
  if(paused()) return RES_SUBSYS_WRONG_MODE;
  if(dt < 0) dt = 0;
  for(ServoAxis* s: servos_) s->stepTrajectory(dt);
  return stepHardware(dt);
}
