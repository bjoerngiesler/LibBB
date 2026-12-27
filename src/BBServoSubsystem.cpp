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
  addSetupCommands();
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
    if(f->paused()) continue;   // in setup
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

Result ServoSubsystem::setupFor(const String& s, ServoBusSetup*& setup, bool anyMode) {
  if(s.length() == 0 || !isDigit(s[0])) return RES_CMD_INVALID_ARGUMENT;
  size_t n = (size_t)s.toInt();
  if(n >= factories_.size()) return RES_CMD_INVALID_ARGUMENT;
  setup = factories_[n]->setup();
  if(setup == nullptr) return RES_SUBSYS_HW_DEPENDENCY_MISSING;
  if(!anyMode && !setup->inSetup()) return RES_SUBSYS_WRONG_MODE;
  return RES_OK;
}

static bool parseByte(const String& s, uint8_t& v) {
  if(s.length() == 0) return false;
  long l = (s.startsWith("0x") || s.startsWith("0X")) ? strtol(s.c_str() + 2, nullptr, 16) : s.toInt();
  if(l < 0 || l > 255) return false;
  v = (uint8_t)l;
  return true;
}

void ServoSubsystem::addSetupCommands() {
  addCommand("buses", "", "servo factories (buses) and their state", [this](const std::vector<String>&, ConsoleStream* s) {
    if(s == nullptr) return RES_OK;
    for(size_t i = 0; i < factories_.size(); i++) {
      ServoFactory* f = factories_[i];
      ServoBusSetup* su = f->setup();
      s->printf("%d %-8s %d servos", (int)i, f->name(), (int)f->numServos());
      if(su) s->printf(", bus %lu baud%s", su->busBaud(), su->inSetup() ? ", IN SETUP" : "");
      s->printf("\n");
    }
    return RES_OK;
  });
  addCommand("setup", "<f> on|off", "pause bus f for the setup commands / resume it", [this](const std::vector<String>& w, ConsoleStream* s) {
    ServoBusSetup* su;
    Result r = setupFor(w[0], su, true);
    if(r != RES_OK) return r;
    if(w[1] == "on") {
      if(!setupAllowed_ || !setupAllowed_()) {
        if(s) s->printf("Servo setup isn't allowed now (e.g. drive on).\n");
        return RES_SUBSYS_WRONG_MODE;
      }
      return su->beginSetup();
    }
    if(w[1] == "off") return su->endSetup();
    return RES_CMD_INVALID_ARGUMENT;
  }, 2, 2);
  addCommand("scan", "<f> [<baud>...]", "find servos (all baud rates if none given)", [this](const std::vector<String>& w, ConsoleStream* s) {
    ServoBusSetup* su;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    std::vector<unsigned long> bauds;
    for(size_t i = 1; i < w.size(); i++) bauds.push_back((unsigned long)w[i].toInt());
    std::vector<ServoBusFound> found;
    r = su->scan(found, bauds, 0, 253, [s](unsigned long baud) { if(s) s->printf("Scanning at %lu...\n", baud); });
    if(r != RES_OK) return r;
    if(s) {
      for(auto& x: found)
        s->printf("  id %3d at %7lu baud, model %d (%s%s)\n", x.id, x.baud, x.model, x.modelName, x.familyGuessed ? ", family guessed" : "");
      s->printf("%d servos found.\n", (int)found.size());
    }
    return RES_OK;
  }, 1, 9);
  addCommand("setid", "<f> <old> <new>", "change a servo's ID", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoBusSetup* su; uint8_t a, b;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    if(!parseByte(w[1], a) || !parseByte(w[2], b)) return RES_CMD_INVALID_ARGUMENT;
    return su->setServoID(a, b);
  }, 3, 3);
  addCommand("setbaud", "<f> <id> <baud>", "change a servo's baud rate", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoBusSetup* su; uint8_t id;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    if(!parseByte(w[1], id)) return RES_CMD_INVALID_ARGUMENT;
    return su->setServoBaud(id, (unsigned long)w[2].toInt());
  }, 3, 3);
  addCommand("busbaud", "<f> <baud>", "the bus's baud rate until setup off", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoBusSetup* su;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    return su->setBusBaud((unsigned long)w[1].toInt());
  }, 2, 2);
  addCommand("centre", "<f> <id>", "store the present position as the servo's centre", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoBusSetup* su; uint8_t id;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    if(!parseByte(w[1], id)) return RES_CMD_INVALID_ARGUMENT;
    return su->setCentreHere(id);
  }, 2, 2);
  addCommand("limits", "<f> <id> <min> <max>", "angle limits in the servo (degrees from the centre)", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoBusSetup* su; uint8_t id;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    if(!parseByte(w[1], id)) return RES_CMD_INVALID_ARGUMENT;
    return su->setAngleLimits(id, w[2].toFloat(), w[3].toFloat());
  }, 4, 4);
  addCommand("reg", "<f> <id> <addr> <len>", "read servo registers", [this](const std::vector<String>& w, ConsoleStream* s) {
    ServoBusSetup* su; uint8_t id, addr, len;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    if(!parseByte(w[1], id) || !parseByte(w[2], addr) || !parseByte(w[3], len) || len == 0 || len > 32) return RES_CMD_INVALID_ARGUMENT;
    uint8_t d[32];
    r = su->readRegisters(id, addr, d, len);
    if(r != RES_OK) return r;
    if(s) {
      for(uint8_t i = 0; i < len; i++) s->printf("%s%d: 0x%02x (%d)", i ? ", " : "", addr + i, d[i], d[i]);
      s->printf("\n");
    }
    return RES_OK;
  }, 4, 4);
  addCommand("regw", "<f> <id> <addr> <byte>...", "write servo registers", [this](const std::vector<String>& w, ConsoleStream*) {
    ServoBusSetup* su; uint8_t id, addr;
    Result r = setupFor(w[0], su);
    if(r != RES_OK) return r;
    if(!parseByte(w[1], id) || !parseByte(w[2], addr)) return RES_CMD_INVALID_ARGUMENT;
    uint8_t d[8]; size_t n = 0;
    for(size_t i = 3; i < w.size(); i++) if(!parseByte(w[i], d[n++])) return RES_CMD_INVALID_ARGUMENT;
    return su->writeRegisters(id, addr, d, (uint8_t)n);
  }, 4, 10);
}
