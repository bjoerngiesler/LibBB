#include "BBFeetechServos.h"
#include <Arduino.h>

using namespace bb;

namespace {
const uint8_t INST_PING = 0x01, INST_READ = 0x02, INST_WRITE = 0x03, INST_SYNC_READ = 0x82, INST_SYNC_WRITE = 0x83;
const uint8_t ID_BROADCAST = 0xfe;
const uint8_t REG_MODEL = 3, REG_ID = 5, REG_MODE = 33, REG_TORQUE = 40, REG_ACC = 41, REG_GOAL = 42,
  REG_TORQUE_LIMIT = 48, REG_STS_LOCK = 55, REG_SCS_LOCK = 48, REG_STATUS = 56;
const int STS_GOAL_LEN = 7, SCS_GOAL_LEN = 6;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
// Sign-magnitude encoding used by the STS family.
uint16_t toSignMag(int v, int bit) { return v < 0 ? (uint16_t)((-v) | (1 << bit)) : (uint16_t)v; }
int fromSignMag(uint16_t v, int bit) { return (v & (1 << bit)) ? -(int)(v & ~(1 << bit)) : (int)v; }
}

// ---------------------------------------------------------------- FeetechServo

FeetechServo::FeetechServo(ServoFactory& f, uint8_t id, FeetechFamily fam):
  ServoAxis(f, id), family_(fam), load_(0), temperature_(0), voltage_(0), current_(0),
  moving_(false), haveStatus_(false), status_(0), model_(-1), presentRaw_(-1) {
}

uint16_t FeetechServo::caps() const {
  uint16_t c = SERVO_CAP_POS_FEEDBACK | SERVO_CAP_SPEED_FEEDBACK | SERVO_CAP_LOAD | SERVO_CAP_TEMPERATURE |
    SERVO_CAP_VOLTAGE | SERVO_CAP_TORQUE_OFF | SERVO_CAP_MOVING_FLAG | SERVO_CAP_FEEDBACK_LIMP;
  if(family_ == FEETECH_STS) c |= SERVO_CAP_CURRENT | SERVO_CAP_HW_PROFILE | SERVO_CAP_MODE_VELOCITY | SERVO_CAP_TORQUE_LIMIT;
  else c |= SERVO_CAP_HW_VELOCITY;
  return c;
}

bool FeetechServo::isMoving() const {
  if(!can(SERVO_CAP_HW_PROFILE) && trajInit_ && !traj_.done()) return true;
  if(haveStatus_) return moving_;
  return ServoAxis::isMoving();
}

uint16_t FeetechServo::word(const uint8_t* p) const {
  return family_ == FEETECH_STS ? (uint16_t)(p[0] | (p[1] << 8)) : (uint16_t)((p[0] << 8) | p[1]);
}

void FeetechServo::putWord(uint8_t* p, uint16_t v) const {
  if(family_ == FEETECH_STS) { p[0] = v & 0xff; p[1] = v >> 8; }
  else { p[0] = v >> 8; p[1] = v & 0xff; }
}

int FeetechServo::encodeGoal(uint8_t* buf, float dt) {
  float spd = stepsPerDeg();
  if(family_ == FEETECH_STS) {
    int acc = 0;   // 0 = the servo's maximum
    if(profAcc_ > 0) acc = (int)clampf(lroundf(jointRateToServo(profAcc_) * spd / 100.0f), 1, 254);
    int pos = 0, speed = 0;
    if(mode_ == SERVO_MODE_VELOCITY) {
      float v = (inverted_ ? -goalVel_ : goalVel_) * (reduction_ < 0 ? -reduction_ : reduction_);
      speed = (int)clampf(lroundf(v * spd), -32767, 32767);
    } else {
      pos = (int)clampf(lroundf(centreRaw() + jointToServo(goal_) * spd), 0, maxRaw());
      if(profVel_ > 0) speed = (int)clampf(lroundf(jointRateToServo(profVel_) * spd), 1, 32767);
    }
    buf[0] = (uint8_t)acc;
    putWord(buf + 1, toSignMag(pos, 15));
    putWord(buf + 3, 0);
    putWord(buf + 5, toSignMag(speed, 15));
    return STS_GOAL_LEN;
  }

  // SCS: speed limit in hardware, profile in software. While the trajectory moves, aim a little ahead
  // of it at its speed, so the servo moves on between updates.
  float target = goal_;
  int speed = profVel_ > 0 ? (int)clampf(lroundf(jointRateToServo(profVel_) * spd), 1, 32767) : 0;
  if(trajInit_ && !traj_.done()) {
    float ahead = 1.5f * (dt > 0.005f ? dt : 0.005f);
    target = traj_.pos() + traj_.vel() * ahead;
    if((traj_.vel() > 0 && target > goal_) || (traj_.vel() < 0 && target < goal_)) target = goal_;
    speed = (int)clampf(lroundf(jointRateToServo(fabsf(traj_.vel())) * spd), 1, 32767);
  }
  int pos = (int)clampf(lroundf(centreRaw() + jointToServo(target) * spd), 0, maxRaw());
  putWord(buf + 0, (uint16_t)pos);
  putWord(buf + 2, 0);
  putWord(buf + 4, (uint16_t)speed);
  return SCS_GOAL_LEN;
}

bool FeetechServo::decodeStatus(const uint8_t* d, int len, uint32_t nowMs) {
  int need = family_ == FEETECH_STS ? 15 : 11;
  if(len < need) return false;
  float spd = stepsPerDeg();
  int raw = fromSignMag(word(d + 0), 15);
  int rawSpeed = fromSignMag(word(d + 2), 15);
  presentRaw_ = raw;
  load_ = clampf(fromSignMag(word(d + 4), 10) / 1000.0f, -1, 1);
  voltage_ = d[6] * 0.1f;
  temperature_ = d[7];
  moving_ = d[10] != 0;
  if(family_ == FEETECH_STS) current_ = fromSignMag(word(d + 13), 15) * 0.0065f;
  haveStatus_ = true;
  setMeasured((raw - centreRaw()) / spd, rawSpeed / spd, true);
  markRead(true, nowMs);
  return true;
}

// ---------------------------------------------------------------- FeetechServoFactory

FeetechServoFactory::FeetechServoFactory(ServoBusPort& port):
  port_(port), pending_(false), replyTimeoutUs_(2000), lastBusUs_(0) {
#if defined(ARDUINO_ARCH_ESP32)
  async_ = true;
#else
  async_ = false;
#endif
  syncRead_[FEETECH_STS] = true;    // STS servos support SYNC READ
  syncRead_[FEETECH_SCS] = false;   // not known for SCS: read one by one
  syncReadMisses_[FEETECH_STS] = syncReadMisses_[FEETECH_SCS] = 0;
}

FeetechServo* FeetechServoFactory::create(uint8_t id, FeetechFamily fam) {
  if(id >= ID_BROADCAST) return nullptr;
  return static_cast<FeetechServo*>(addServo(new FeetechServo(*this, id, fam)));
}

bool FeetechServoFactory::haveFamily(FeetechFamily fam) const {
  for(ServoAxis* s: servos_) if(static_cast<FeetechServo*>(s)->family_ == fam) return true;
  return false;
}

void FeetechServoFactory::sendPacket(uint8_t id, uint8_t instr, const uint8_t* params, size_t len) {
  tx_.resize(len + 6);
  tx_[0] = 0xff; tx_[1] = 0xff; tx_[2] = id; tx_[3] = (uint8_t)(len + 2); tx_[4] = instr;
  uint8_t sum = id + (uint8_t)(len + 2) + instr;
  for(size_t i = 0; i < len; i++) { tx_[5 + i] = params[i]; sum += params[i]; }
  tx_[5 + len] = ~sum;
  port_.write(tx_.data(), tx_.size());
}

unsigned long FeetechServoFactory::replyTimeFor(size_t bytes) const {
  return replyTimeoutUs_ + (unsigned long)(bytes * port_.byteTimeUs() * 3 / 2);
}

bool FeetechServoFactory::readPacket(uint8_t& id, uint8_t& status, uint8_t* data, uint8_t maxLen, uint8_t& len,
                                     unsigned long deadline) {
  // state: 0 = want ff, 1 = want 2nd ff, 2 = id, 3 = len, 4 = status, 5 = data, 6 = checksum
  int state = 0;
  uint8_t plen = 0, n = 0, sum = 0;
  while((long)(deadline - port_.micros()) > 0) {
    int c = port_.read();
    if(c < 0) continue;
    switch(state) {
    case 0: if(c == 0xff) state = 1; break;
    case 1: state = (c == 0xff) ? 2 : 0; break;
    case 2: if(c == 0xff) break;   // extra header byte
      id = (uint8_t)c; sum = id; state = 3; break;
    case 3: plen = (uint8_t)c; sum += plen;
      if(plen < 2 || plen - 2 > maxLen) { state = 0; break; }
      len = plen - 2; n = 0; state = 4; break;
    case 4: status = (uint8_t)c; sum += status; state = len ? 5 : 6; break;
    case 5: data[n++] = (uint8_t)c; sum += (uint8_t)c; if(n >= len) state = 6; break;
    case 6: return (uint8_t)~sum == (uint8_t)c;
    }
  }
  return false;
}

int FeetechServoFactory::receiveReply(uint8_t id, uint8_t* data, uint8_t len, unsigned long timeoutUs) {
  unsigned long deadline = port_.micros() + timeoutUs;
  uint8_t rid, status, rlen;
  uint8_t tmp[32];
  while((long)(deadline - port_.micros()) > 0) {
    if(!readPacket(rid, status, tmp, sizeof(tmp), rlen, deadline)) return -1;
    if(rid != id || rlen != len) continue;   // stray reply
    for(uint8_t i = 0; i < len; i++) data[i] = tmp[i];
    return status;
  }
  return -1;
}

bool FeetechServoFactory::ping(uint8_t id) {
  port_.discardInput();
  sendPacket(id, INST_PING, nullptr, 0);
  return receiveReply(id, nullptr, 0, replyTimeFor(6)) >= 0;
}

bool FeetechServoFactory::readRegisters(uint8_t id, uint8_t addr, uint8_t* data, uint8_t len) {
  uint8_t p[2] = {addr, len};
  port_.discardInput();
  sendPacket(id, INST_READ, p, 2);
  return receiveReply(id, data, len, replyTimeFor(len + 6)) >= 0;
}

bool FeetechServoFactory::writeRegisters(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len) {
  uint8_t p[32];
  if(len > sizeof(p) - 1) return false;
  p[0] = addr;
  for(uint8_t i = 0; i < len; i++) p[1 + i] = data[i];
  port_.discardInput();
  sendPacket(id, INST_WRITE, p, len + 1);
  if(id == ID_BROADCAST) return true;
  return receiveReply(id, nullptr, 0, replyTimeFor(6)) >= 0;
}

bool FeetechServoFactory::changeID(uint8_t oldID, uint8_t newID, FeetechFamily fam) {
  if(newID >= ID_BROADCAST) return false;
  uint8_t lockReg = fam == FEETECH_STS ? REG_STS_LOCK : REG_SCS_LOCK;
  uint8_t zero = 0, one = 1;
  if(!writeRegisters(oldID, lockReg, &zero, 1)) return false;
  if(!writeRegisters(oldID, REG_ID, &newID, 1)) return false;
  return writeRegisters(newID, lockReg, &one, 1);
}

Result FeetechServoFactory::begin() {
  bool all = true;
  uint32_t nowMs = millis();
  for(ServoAxis* a: servos_) {
    FeetechServo* s = static_cast<FeetechServo*>(a);
    uint8_t d[16];
    if(!ping(s->id_)) { s->markRead(false, nowMs); all = false; continue; }
    if(readRegisters(s->id_, REG_MODEL, d, 2)) s->model_ = s->word(d);
    uint8_t len = statusLen(s->family_);
    if(!readRegisters(s->id_, REG_STATUS, d, len) || !s->decodeStatus(d, len, nowMs)) { s->markRead(false, nowMs); all = false; }
  }
  return all ? RES_OK : RES_SUBSYS_HW_DEPENDENCY_MISSING;
}

bool FeetechServoFactory::writeSettings(FeetechServo* s) {
  bool ok = true;
  if(s->modeDirty_ && s->family_ == FEETECH_STS) {
    uint8_t m = s->mode_ == SERVO_MODE_VELOCITY ? 1 : 0;
    if(writeRegisters(s->id_, REG_MODE, &m, 1)) s->modeDirty_ = false; else ok = false;
  } else s->modeDirty_ = false;
  if(s->torqueLimitDirty_ && s->family_ == FEETECH_STS) {
    uint8_t d[2]; s->putWord(d, (uint16_t)lroundf(s->torqueLimit_ * 1000));
    if(writeRegisters(s->id_, REG_TORQUE_LIMIT, d, 2)) s->torqueLimitDirty_ = false; else ok = false;
  } else s->torqueLimitDirty_ = false;
  if(s->torqueDirty_) {
    uint8_t t = s->torque_ ? 1 : 0;
    if(writeRegisters(s->id_, REG_TORQUE, &t, 1)) s->torqueDirty_ = false; else ok = false;
  }
  s->markWrite(ok);
  return ok;
}

void FeetechServoFactory::syncWriteGoals(FeetechFamily fam, float dt) {
  uint8_t blockLen = fam == FEETECH_STS ? STS_GOAL_LEN : SCS_GOAL_LEN;
  std::vector<uint8_t> p;
  p.reserve(2 + servos_.size() * (blockLen + 1));
  p.push_back(fam == FEETECH_STS ? REG_ACC : REG_GOAL);
  p.push_back(blockLen);
  for(ServoAxis* a: servos_) {
    FeetechServo* s = static_cast<FeetechServo*>(a);
    if(s->family_ != fam || !s->torque_ || !s->haveMeasured_) continue;   // never before the first reading
    if(!s->goalDirty_ && !s->profileDirty_) continue;
    uint8_t block[8];
    s->encodeGoal(block, dt);
    p.push_back(s->id_);
    for(uint8_t i = 0; i < blockLen; i++) p.push_back(block[i]);
    s->goalDirty_ = s->profileDirty_ = false;
  }
  if(p.size() > 2) sendPacket(ID_BROADCAST, INST_SYNC_WRITE, p.data(), p.size());
}

void FeetechServoFactory::requestStatus(FeetechFamily fam) {
  std::vector<uint8_t>& ids = pendingIDs_[fam];
  ids.clear();
  for(ServoAxis* a: servos_) if(static_cast<FeetechServo*>(a)->family_ == fam) ids.push_back(a->id());
  if(ids.empty()) return;
  std::vector<uint8_t> p;
  p.push_back(REG_STATUS);
  p.push_back(statusLen(fam));
  for(uint8_t id: ids) p.push_back(id);
  port_.discardInput();
  sendPacket(ID_BROADCAST, INST_SYNC_READ, p.data(), p.size());
}

void FeetechServoFactory::collectStatus(FeetechFamily fam) {
  std::vector<uint8_t>& ids = pendingIDs_[fam];
  if(ids.empty()) return;
  uint8_t len = statusLen(fam);
  uint32_t nowMs = millis();
  unsigned long deadline = port_.micros() + replyTimeFor(ids.size() * (len + 6));
  std::vector<bool> got(ids.size(), false);
  size_t numGot = 0;
  uint8_t rid, status, rlen, d[32];
  while(numGot < ids.size() && readPacket(rid, status, d, sizeof(d), rlen, deadline)) {
    if(rlen != len) continue;
    for(size_t i = 0; i < ids.size(); i++) {
      if(ids[i] != rid || got[i]) continue;
      FeetechServo* s = static_cast<FeetechServo*>(servoWithID(rid));
      if(s && s->decodeStatus(d, rlen, nowMs)) { s->status_ = status; got[i] = true; numGot++; }
      break;
    }
  }
  for(size_t i = 0; i < ids.size(); i++) {
    if(got[i]) continue;
    FeetechServo* s = static_cast<FeetechServo*>(servoWithID(ids[i]));
    if(s) s->markRead(false, nowMs);
    failedTransfers_++;
  }
  // No answer from anyone, several times in a row, though servos answered before: the servos probably
  // don't know SYNC READ. Fall back to reading them one by one.
  if(numGot == 0) {
    bool anySeen = false;
    for(ServoAxis* a: servos_) {
      FeetechServo* s = static_cast<FeetechServo*>(a);
      if(s->family_ == fam && s->haveMeasured_) anySeen = true;
    }
    if(anySeen && ++syncReadMisses_[fam] >= 3) syncRead_[fam] = false;
  } else syncReadMisses_[fam] = 0;
  ids.clear();
}

void FeetechServoFactory::readStatusOneByOne(FeetechFamily fam) {
  uint8_t len = statusLen(fam), d[32];
  uint32_t nowMs = millis();
  for(ServoAxis* a: servos_) {
    FeetechServo* s = static_cast<FeetechServo*>(a);
    if(s->family_ != fam) continue;
    uint8_t p[2] = {REG_STATUS, len};
    port_.discardInput();
    sendPacket(s->id_, INST_READ, p, 2);
    int status = receiveReply(s->id_, d, len, replyTimeFor(len + 6));
    if(status >= 0 && s->decodeStatus(d, len, nowMs)) s->status_ = (uint8_t)status;
    else { s->markRead(false, nowMs); failedTransfers_++; }
  }
}

Result FeetechServoFactory::stepHardware(float dt) {
  unsigned long t0 = port_.micros();
  FeetechFamily fams[2] = {FEETECH_STS, FEETECH_SCS};

  // 1. replies to last step's SYNC READ
  if(pending_) {
    for(FeetechFamily f: fams) collectStatus(f);
    pending_ = false;
  }

  // 2. settings, one servo at a time
  for(ServoAxis* a: servos_) {
    FeetechServo* s = static_cast<FeetechServo*>(a);
    if(s->modeDirty_ || s->torqueDirty_ || s->torqueLimitDirty_) writeSettings(s);
  }

  // 3. goals
  for(FeetechFamily f: fams) if(haveFamily(f)) syncWriteGoals(f, dt);

  // 4. status. Only one SYNC READ can be outstanding on the bus: in async mode the last one stays
  // pending until the next step, earlier ones are collected right away.
  FeetechFamily syncFams[2];
  int numSync = 0;
  for(FeetechFamily f: fams) {
    if(!haveFamily(f)) continue;
    if(syncRead_[f]) syncFams[numSync++] = f;
    else readStatusOneByOne(f);
  }
  for(int i = 0; i < numSync; i++) {
    requestStatus(syncFams[i]);
    if(async_ && i == numSync - 1) pending_ = true;
    else collectStatus(syncFams[i]);
  }

  lastBusUs_ = port_.micros() - t0;
  return RES_OK;
}

// ---------------------------------------------------------------- Arduino port

#if defined(ARDUINO)
SerialServoBusPort::SerialServoBusPort(HardwareSerial& ser, unsigned long baud, int dirPin, bool echo):
  ser_(ser), dirPin_(dirPin), echo_(echo) {
  byteTimeUs_ = baud > 0 ? (unsigned int)((10000000UL + baud - 1) / baud) : 10;
  if(byteTimeUs_ < 1) byteTimeUs_ = 1;
  if(dirPin_ >= 0) { pinMode(dirPin_, OUTPUT); digitalWrite(dirPin_, LOW); }
}

void SerialServoBusPort::write(const uint8_t* buf, size_t len) {
  if(dirPin_ >= 0) digitalWrite(dirPin_, HIGH);
  ser_.write(buf, len);
  ser_.flush();
  if(dirPin_ >= 0) digitalWrite(dirPin_, LOW);
  if(echo_) {
    unsigned long deadline = ::micros() + 1000 + len * byteTimeUs_;
    size_t n = 0;
    while(n < len && (long)(deadline - ::micros()) > 0) if(ser_.read() >= 0) n++;
  }
}
#endif
