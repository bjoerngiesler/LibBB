#include "BBSimServos.h"
#include <Arduino.h>

using namespace bb;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

SimServo::SimServo(ServoFactory& f, uint8_t id, uint16_t caps):
  ServoAxis(f, id), caps_(caps), phys_(0), physVel_(0), maxSpeed_(400), tau_(0.03f), ext_(0),
  yieldRate_(200), load_(0), temperature_(30), voltage_(12), stallCurrent_(2.7f), noise_(0),
  hwInit_(false), online_(true), rng_(12345u + id) {
}

void SimServo::simulate(float dt) {
  if(dt <= 0) return;
  float sign = inverted_ ? -1.0f : 1.0f;
  float before = phys_;
  float limit = torque_ ? torqueLimit_ : 0.0f;

  // Velocity the servo's own controller asks for.
  float vDrive = 0;
  // A real factory reads a feedback servo before it sends goals; until then the servo holds still.
  bool drive = torque_ && (haveMeasured_ || !can(SERVO_CAP_POS_FEEDBACK));
  if(drive) {
    if(mode_ == SERVO_MODE_VELOCITY) {
      vDrive = sign * goalVel_ * (reduction_ < 0 ? -reduction_ : reduction_);
    } else {
      float target;
      if(can(SERVO_CAP_HW_PROFILE)) {
        if(!hwInit_) { hwProfile_.reset(phys_); hwInit_ = true; }
        hwProfile_.setLimits(jointRateToServo(profVel_), jointRateToServo(profAcc_));
        hwProfile_.setGoal(jointToServo(goal_));
        hwProfile_.step(dt);
        target = hwProfile_.pos();
      } else {
        target = jointToServo(commanded());
      }
      vDrive = (target - phys_) / (tau_ > dt ? tau_ : dt);
    }
    vDrive = clampf(vDrive, -maxSpeed_, maxSpeed_);
  } else {
    hwInit_ = false;
  }

  // Torque balance: the servo can hold against |ext| up to its limit; beyond, it gives way.
  float aext = fabsf(ext_);
  if(aext > limit) {
    float yield = (aext - limit) * yieldRate_ * (ext_ > 0 ? 1.0f : -1.0f);
    phys_ += yield * dt;
    load_ = ext_ > 0 ? -limit : limit;
  } else {
    phys_ += vDrive * dt;
    load_ = clampf(-ext_ + 0.2f * vDrive / maxSpeed_, -1, 1);
    if(!torque_) load_ = 0;
  }
  physVel_ = (phys_ - before) / dt;
}

SimServo* SimServoFactory::create(uint8_t id, uint16_t caps) {
  return static_cast<SimServo*>(addServo(new SimServo(*this, id, caps)));
}

Result SimServoFactory::stepHardware(float dt) {
  uint32_t nowMs = millis();
  for(size_t i = 0; i < servos_.size(); i++) {
    SimServo* s = simServo(i);
    if(s->online_) s->simulate(dt);

    if(!s->can(SERVO_CAP_POS_FEEDBACK)) {
      // Nothing to read: a PWM servo is "available" as long as we send pulses.
      s->markRead(true, nowMs);
      continue;
    }
    if(!s->online_) {
      s->markRead(false, nowMs);
      failedTransfers_++;
      continue;
    }
    float n = 0;
    if(s->noise_ > 0) {
      s->rng_ = s->rng_ * 1664525u + 1013904223u;
      n = ((s->rng_ >> 8) / 16777216.0f * 2 - 1) * s->noise_;
    }
    if(!s->torque_ && !s->can(SERVO_CAP_FEEDBACK_LIMP)) {
      s->markRead(true, nowMs);
      continue;
    }
    s->setMeasured(s->phys_ + n, s->physVel_, s->can(SERVO_CAP_SPEED_FEEDBACK));
    s->markRead(true, nowMs);
  }
  return RES_OK;
}
