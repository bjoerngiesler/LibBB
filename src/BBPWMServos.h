#if !defined(BBPWMSERVOS_H)
#define BBPWMSERVOS_H

// Hobby (PWM) servos behind the generic servo interface. No feedback: present() is the software
// trajectory (presentIsEstimated() is true), speed and acceleration limits run in software. Torque off
// stops the pulses; most analog servos go limp then, some digital ones hold their last position.
//
// The factory drives a PWMServoOutput backend:
//   PCA9685ServoOutput   16 channels over I2C (any board with Wire); all changed channels go out in
//                        few transfers per step
//   ESP32LEDCServoOutput the ESP32's LEDC PWM on any pin
// A standard servo reads a new pulse every 20 ms (50 Hz), so stepping faster than that gains nothing.

#include "BBServoAxis.h"

namespace bb {

class PWMServoOutput {
public:
  virtual ~PWMServoOutput() {}
  virtual Result begin() = 0;
  virtual unsigned numChannels() const = 0;
  virtual void setPulse(unsigned channel, float us) = 0;  // takes effect at flush()
  virtual void setOff(unsigned channel) = 0;               // no pulses
  virtual Result flush() { return RES_OK; }
};

class PWMServoFactory;

class PWMServo: public ServoAxis {
public:
  uint16_t caps() const override { return SERVO_CAP_TORQUE_OFF; }
  // Pulse width at two servo angles; defaults 1000 us = -45 deg, 2000 us = +45 deg (safe for any
  // servo; most digital ones take 500..2500 us for about -90..+90 deg).
  void setPulseRange(float usA, float servoDegA, float usB, float servoDegB);
  float pulseForServoDeg(float deg) const;
  // Hard pulse limits, whatever the angle (protects servos with a smaller range).
  void setPulseLimits(float usMin, float usMax) { usMin_ = usMin; usMax_ = usMax; }
  unsigned channel() const { return id_; }
  float lastPulse() const { return lastPulse_; }

protected:
  friend class PWMServoFactory;
  PWMServo(ServoFactory& f, uint8_t channel);
  float usA_, degA_, usB_, degB_, usMin_, usMax_, lastPulse_;
  bool off_;
};

class PWMServoFactory: public ServoFactory {
public:
  PWMServoFactory(PWMServoOutput& out): out_(out) {}
  const char* name() const override { return "pwm"; }
  Result begin() override { return out_.begin(); }
  PWMServo* create(uint8_t channel);
  PWMServo* pwmServo(size_t i) { return static_cast<PWMServo*>(servo(i)); }
protected:
  Result stepHardware(float dt) override;
  PWMServoOutput& out_;
};

// PCA9685: 16 channels, 12 bit. The I2C transfer is a virtual function so it can be tested off the
// board; on Arduino use PCA9685ServoOutputWire.
class PCA9685ServoOutput: public PWMServoOutput {
public:
  PCA9685ServoOutput(uint8_t addr = 0x40, float freqHz = 50, float oscHz = 25e6f);
  Result begin() override;
  unsigned numChannels() const override { return 16; }
  void setPulse(unsigned channel, float us) override;
  void setOff(unsigned channel) override;
  Result flush() override;
  // The internal oscillator is off by a few percent from 25 MHz; measure a pulse and correct here.
  void setOscillator(float hz) { oscHz_ = hz; }
  float frequency() const { return freqHz_; }
  uint16_t counts(unsigned channel) const { return channel < 16 ? counts_[channel] : 0; }
  // Largest I2C write (bytes, including the register byte); 32 fits every Arduino core's buffer.
  void setMaxTransfer(unsigned n) { maxTransfer_ = n < 5 ? 5 : n; }
protected:
  virtual bool i2cWrite(const uint8_t* data, size_t len) = 0;
  uint8_t addr_;
  float freqHz_, oscHz_;
  uint16_t counts_[16];   // 0x1000 = full off
  uint16_t dirty_;
  unsigned maxTransfer_;
};

}

#if defined(ARDUINO) && __has_include(<Wire.h>)
#include <Wire.h>
namespace bb {
class PCA9685ServoOutputWire: public PCA9685ServoOutput {
public:
  // Call wire.begin() (and setClock()) yourself.
  PCA9685ServoOutputWire(TwoWire& wire, uint8_t addr = 0x40, float freqHz = 50): PCA9685ServoOutput(addr, freqHz), wire_(wire) {}
protected:
  bool i2cWrite(const uint8_t* data, size_t len) override;
  TwoWire& wire_;
};
}
#endif

#if defined(ARDUINO_ARCH_ESP32)
#include <vector>
namespace bb {
class ESP32LEDCServoOutput: public PWMServoOutput {
public:
  // Channel n of the factory = pins[n].
  ESP32LEDCServoOutput(const std::vector<int>& pins, float freqHz = 50, uint8_t resolutionBits = 14);
  Result begin() override;
  unsigned numChannels() const override { return pins_.size(); }
  void setPulse(unsigned channel, float us) override;
  void setOff(unsigned channel) override;
protected:
  std::vector<int> pins_;
  float freqHz_;
  uint8_t bits_;
};
}
#endif

#endif // BBPWMSERVOS_H
