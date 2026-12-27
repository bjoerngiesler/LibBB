#include "BBPWMServos.h"
#include <Arduino.h>

using namespace bb;

// ---------------------------------------------------------------- PWMServo

PWMServo::PWMServo(ServoFactory& f, uint8_t channel):
  ServoAxis(f, channel), usA_(1000), degA_(-45), usB_(2000), degB_(45), usMin_(400), usMax_(2600),
  lastPulse_(0), off_(true) {
  available_ = true;
  goalDirty_ = true;   // send the first pulse at the first step
}

void PWMServo::setPulseRange(float usA, float servoDegA, float usB, float servoDegB) {
  if(servoDegA == servoDegB) return;
  usA_ = usA; degA_ = servoDegA; usB_ = usB; degB_ = servoDegB;
  goalDirty_ = true;
}

float PWMServo::pulseForServoDeg(float deg) const {
  float us = usA_ + (deg - degA_) * (usB_ - usA_) / (degB_ - degA_);
  return us < usMin_ ? usMin_ : (us > usMax_ ? usMax_ : us);
}

PWMServo* PWMServoFactory::create(uint8_t channel) {
  if(channel >= out_.numChannels()) return nullptr;
  return static_cast<PWMServo*>(addServo(new PWMServo(*this, channel)));
}

Result PWMServoFactory::stepHardware(float dt) {
  uint32_t nowMs = millis();
  for(ServoAxis* a: servos_) {
    PWMServo* s = static_cast<PWMServo*>(a);
    if(!s->torque_) {
      if(!s->off_) { out_.setOff(s->id_); s->off_ = true; s->lastPulse_ = 0; }
    } else if(s->goalDirty_ || s->off_) {
      float us = s->pulseForServoDeg(s->jointToServo(s->commanded()));
      out_.setPulse(s->id_, us);
      s->lastPulse_ = us;
      s->off_ = false;
      s->goalDirty_ = false;
    }
    s->torqueDirty_ = false;
    s->markRead(true, nowMs);
  }
  Result res = out_.flush();
  if(res != RES_OK) failedTransfers_++;
  return res;
}

// ---------------------------------------------------------------- PCA9685

namespace {
const uint8_t PCA_MODE1 = 0x00, PCA_MODE2 = 0x01, PCA_LED0 = 0x06, PCA_PRESCALE = 0xfe;
const uint16_t PCA_FULL_OFF = 0x1000;
}

PCA9685ServoOutput::PCA9685ServoOutput(uint8_t addr, float freqHz, float oscHz):
  addr_(addr), freqHz_(freqHz), oscHz_(oscHz), dirty_(0), maxTransfer_(32) {
  for(int i = 0; i < 16; i++) counts_[i] = PCA_FULL_OFF;
}

Result PCA9685ServoOutput::begin() {
  long pre = lroundf(oscHz_ / (4096.0f * freqHz_)) - 1;
  if(pre < 3) pre = 3;
  if(pre > 255) pre = 255;
  freqHz_ = oscHz_ / (4096.0f * (pre + 1));   // the frequency we really get
  uint8_t sleep[2] = {PCA_MODE1, 0x10}, prescale[2] = {PCA_PRESCALE, (uint8_t)pre},
    wake[2] = {PCA_MODE1, 0x20}, restart[2] = {PCA_MODE1, 0xa0}, mode2[2] = {PCA_MODE2, 0x04};
  if(!i2cWrite(sleep, 2) || !i2cWrite(prescale, 2) || !i2cWrite(wake, 2)) return RES_SUBSYS_COMM_ERROR;
  delayMicroseconds(600);   // oscillator start-up, 500 us
  if(!i2cWrite(restart, 2) || !i2cWrite(mode2, 2)) return RES_SUBSYS_COMM_ERROR;
  dirty_ = 0xffff;          // all channels off until set
  return flush();
}

void PCA9685ServoOutput::setPulse(unsigned ch, float us) {
  if(ch >= 16) return;
  long c = lroundf(us * freqHz_ * 4096.0f / 1e6f);
  if(c < 0) c = 0;
  if(c > 4095) c = 4095;
  if(counts_[ch] != c) { counts_[ch] = (uint16_t)c; dirty_ |= 1 << ch; }
}

void PCA9685ServoOutput::setOff(unsigned ch) {
  if(ch >= 16) return;
  if(counts_[ch] != PCA_FULL_OFF) { counts_[ch] = PCA_FULL_OFF; dirty_ |= 1 << ch; }
}

Result PCA9685ServoOutput::flush() {
  unsigned perTransfer = (maxTransfer_ - 1) / 4;
  uint8_t buf[1 + 16 * 4];
  unsigned ch = 0;
  bool ok = true;
  while(ch < 16) {
    if(!(dirty_ & (1 << ch))) { ch++; continue; }
    // a run of dirty channels, at most perTransfer long
    unsigned first = ch, n = 0;
    while(ch < 16 && (dirty_ & (1 << ch)) && n < perTransfer) { ch++; n++; }
    buf[0] = PCA_LED0 + 4 * first;
    for(unsigned i = 0; i < n; i++) {
      uint16_t off = counts_[first + i];
      buf[1 + 4*i] = 0; buf[2 + 4*i] = 0;          // ON at count 0
      buf[3 + 4*i] = off & 0xff; buf[4 + 4*i] = off >> 8;
    }
    if(i2cWrite(buf, 1 + 4 * n)) {
      for(unsigned i = 0; i < n; i++) dirty_ &= ~(1 << (first + i));
    } else ok = false;
  }
  return ok ? RES_OK : RES_SUBSYS_COMM_ERROR;
}

#if defined(ARDUINO) && __has_include(<Wire.h>)
bool PCA9685ServoOutputWire::i2cWrite(const uint8_t* data, size_t len) {
  wire_.beginTransmission(addr_);
  wire_.write(data, len);
  return wire_.endTransmission() == 0;
}
#endif

// ---------------------------------------------------------------- ESP32 LEDC

#if defined(ARDUINO_ARCH_ESP32)
ESP32LEDCServoOutput::ESP32LEDCServoOutput(const std::vector<int>& pins, float freqHz, uint8_t bits):
  pins_(pins), freqHz_(freqHz), bits_(bits) {
}

Result ESP32LEDCServoOutput::begin() {
  for(size_t i = 0; i < pins_.size(); i++) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if(!ledcAttach(pins_[i], (uint32_t)freqHz_, bits_)) return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
#else
    ledcSetup(i, freqHz_, bits_);
    ledcAttachPin(pins_[i], i);
#endif
    setOff(i);
  }
  return RES_OK;
}

void ESP32LEDCServoOutput::setPulse(unsigned ch, float us) {
  if(ch >= pins_.size()) return;
  uint32_t duty = (uint32_t)lroundf(us * freqHz_ * (float)(1UL << bits_) / 1e6f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pins_[ch], duty);
#else
  ledcWrite(ch, duty);
#endif
}

void ESP32LEDCServoOutput::setOff(unsigned ch) {
  if(ch >= pins_.size()) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pins_[ch], 0);
#else
  ledcWrite(ch, 0);
#endif
}
#endif
