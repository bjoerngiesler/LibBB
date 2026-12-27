#include "BBServoSubsystem.h"
#include "BBConsole.h"

using namespace bb;

Result ServoSubsystem::initialize(const char* name) {
  addCommand("list", "", "list all servos", [this](const std::vector<String>&, ConsoleStream* s) {
    for(size_t i = 0; i < numServos(); i++) printServo(s, i, false);
    if(numServos() == 0 && s) s->printf("No servos.\n");
    return RES_OK;
  });
  addCommand("info", "<n>", "everything servo n reports", [this](const std::vector<String>& w, ConsoleStream* s) {
    ServoAxis* sv; size_t n;
    if(!parseServo(w[0], sv, n)) return RES_CMD_INVALID_ARGUMENT;
    printServo(s, n, true);
    return RES_OK;
  }, 1, 1);
  addCommand("goal", "<n> <deg> [<vel> <acc>]", "move servo n (joint degrees, deg/s, deg/s^2; 0 = unlimited)",
             [this](const std::vector<String>& w, ConsoleStream*) {
    ServoAxis* sv; size_t n;
    if(!parseServo(w[0], sv, n) || (w.size() != 2 && w.size() != 4)) return RES_CMD_INVALID_ARGUMENT;
    if(w.size() == 4) return sv->setGoal(w[1].toFloat(), w[2].toFloat(), w[3].toFloat());
    return sv->setGoal(w[1].toFloat());
  }, 2, 4);
  addCommand("torque", "<n> on|off", "switch servo n's torque", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoAxis* sv; size_t n;
    if(!parseServo(w[0], sv, n)) return RES_CMD_INVALID_ARGUMENT;
    if(w[1] == "on") return sv->setTorque(true);
    if(w[1] == "off") return sv->setTorque(false);
    return RES_CMD_INVALID_ARGUMENT;
  }, 2, 2);
  addCommand("limit", "<n> <share>", "torque limit 0..1", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoAxis* sv; size_t n;
    if(!parseServo(w[0], sv, n)) return RES_CMD_INVALID_ARGUMENT;
    return sv->setTorqueLimit(w[1].toFloat());
  }, 2, 2);
  return Subsystem::initialize(name, "Servos (generic: Feetech, PWM, simulation)", "");
}

Result ServoSubsystem::addFactory(ServoFactory* f) {
  if(f == nullptr) return RES_CMD_INVALID_ARGUMENT;
  for(ServoFactory* g: factories_) if(g == f) return RES_COMMON_DUPLICATE_IN_LIST;
  factories_.push_back(f);
  return RES_OK;
}

Result ServoSubsystem::start(ConsoleStream* stream) {
  Result res = RES_OK;
  for(ServoFactory* f: factories_) {
    Result r = f->begin();
    if(r != RES_OK) {
      res = r;
      if(stream) stream->printf("%s: %s\n", f->name(), errorMessage(r));
    }
  }
  // Missing servos are retried every step; the subsystem runs anyway.
  operationStatus_ = res;
  return Subsystem::start(stream);
}

Result ServoSubsystem::stop(ConsoleStream* stream) {
  return Subsystem::stop(stream);
}

Result ServoSubsystem::step() {
  if(!isStarted()) return RES_SUBSYS_NOT_STARTED;
  Result res = RES_OK;
  for(ServoFactory* f: factories_) {
    Result r = f->step();
    if(r != RES_OK) res = r;
  }
  bool all = true;
  for(size_t i = 0; i < numServos(); i++) if(!servo(i)->available()) all = false;
  operationStatus_ = (res == RES_OK && all) ? RES_OK : RES_SUBSYS_HW_DEPENDENCY_MISSING;
  return res;
}

size_t ServoSubsystem::numServos() const {
  size_t n = 0;
  for(ServoFactory* f: factories_) n += f->numServos();
  return n;
}

ServoAxis* ServoSubsystem::servo(size_t n) {
  for(ServoFactory* f: factories_) {
    if(n < f->numServos()) return f->servo(n);
    n -= f->numServos();
  }
  return nullptr;
}

bool ServoSubsystem::parseServo(const String& s, ServoAxis*& sv, size_t& n) {
  if(s.length() == 0 || !isDigit(s[0])) return false;
  n = (size_t)s.toInt();
  sv = servo(n);
  return sv != nullptr;
}

void ServoSubsystem::printServo(ConsoleStream* stream, size_t n, bool full) {
  if(stream == nullptr) return;
  ServoAxis* s = servo(n);
  if(s == nullptr) return;
  stream->printf("%2d %-8s id %3d %s pos %7.2f%s goal %7.2f%s%s\n", (int)n, s->factory().name(), s->id(),
                 s->available() ? "ok  " : "MISS", s->present(), s->presentIsEstimated() ? "~" : " ", s->goal(),
                 s->torque() ? "" : " limp", s->isMoving() ? " moving" : "");
  if(!full) return;
  stream->printf("   range %.1f..%.1f offset %.2f reduction %.3f%s, profile %.1f deg/s %.1f deg/s^2\n",
                 s->rangeMin(), s->rangeMax(), s->offset(), s->reduction(), s->inverted() ? " inverted" : "",
                 s->profileVel(), s->profileAcc());
  float v = s->presentVelocity();
  if(!isnan(v)) stream->printf("   velocity %.1f deg/s\n", v);
  if(s->can(SERVO_CAP_LOAD)) stream->printf("   load %.3f\n", s->load());
  if(s->can(SERVO_CAP_CURRENT)) stream->printf("   current %.3f A\n", s->current());
  if(s->can(SERVO_CAP_VOLTAGE)) stream->printf("   voltage %.1f V\n", s->voltage());
  if(s->can(SERVO_CAP_TEMPERATURE)) stream->printf("   temperature %.0f C\n", s->temperature());
  if(s->can(SERVO_CAP_TORQUE_LIMIT)) stream->printf("   torque limit %.2f\n", s->torqueLimit());
  stream->printf("   failed reads %u, failed writes %u, caps 0x%04x\n", s->failedReads(), s->failedWrites(), s->caps());
}

void ServoSubsystem::printExtendedStatus(ConsoleStream* stream) {
  for(size_t i = 0; i < numServos(); i++) printServo(stream, i, false);
  for(ServoFactory* f: factories_) if(stream) stream->printf("%s: %u failed transfers\n", f->name(), f->failedTransfers());
}
