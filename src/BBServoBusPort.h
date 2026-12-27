#if !defined(BBSERVOBUSPORT_H)
#define BBSERVOBUSPORT_H

// Byte port of a half-duplex servo bus. The Arduino adapter wraps a HardwareSerial (optionally with
// a direction pin); host tests plug in a simulated bus.

#include <stdint.h>
#include <stddef.h>

namespace bb {

class ServoBusPort {
public:
  virtual ~ServoBusPort() {}
  // Send bytes and return once they are on the wire (so the bus can turn around).
  virtual void write(const uint8_t* buf, size_t len) = 0;
  virtual int available() = 0;
  virtual int read() = 0;              // -1 if nothing there
  virtual void discardInput() { while(read() >= 0); }
  virtual unsigned long micros() = 0;  // clock for reply timeouts
  // Microseconds per byte on the wire (10 bits per byte).
  virtual unsigned int byteTimeUs() const = 0;
  // Bus speed. setBaud() is only used by the setup functions (scan, changing a servo's baud rate).
  virtual unsigned long baud() const = 0;
  virtual bool setBaud(unsigned long baud) = 0;
};

}

#if defined(ARDUINO)
#include <Arduino.h>

namespace bb {

// HardwareSerial adapter. Call port.begin(...) yourself (pins, baud), then pass it here with the same
// baud rate. dirPin: high while sending, for boards with a separate direction line; -1 for boards that
// switch by themselves (WaveShare bus servo adapter, WaveShare ESP32 servo driver). echo: the board
// hands our own bytes back to RX (single-wire setups); they are dropped.
class SerialServoBusPort: public ServoBusPort {
public:
  SerialServoBusPort(HardwareSerial& ser, unsigned long baud, int dirPin = -1, bool echo = false);
  void write(const uint8_t* buf, size_t len) override;
  int available() override { return ser_.available(); }
  int read() override { return ser_.read(); }
  unsigned long micros() override { return ::micros(); }
  unsigned int byteTimeUs() const override { return byteTimeUs_; }
  unsigned long baud() const override { return baud_; }
  // ESP32: updateBaudRate(), pins stay. Elsewhere end() + begin(baud) with the default pins.
  bool setBaud(unsigned long baud) override;
protected:
  HardwareSerial& ser_;
  int dirPin_;
  bool echo_;
  unsigned long baud_;
  unsigned int byteTimeUs_;
};

}
#endif // ARDUINO

#endif // BBSERVOBUSPORT_H
