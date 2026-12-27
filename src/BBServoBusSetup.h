#if !defined(BBSERVOBUSSETUP_H)
#define BBSERVOBUSSETUP_H

// Setup and repair functions of a servo bus: scan, change a servo's ID or baud rate, store its centre,
// raw register access. Offered by factories whose bus supports it (ServoFactory::setup() returns
// nullptr otherwise). Everything here blocks and writes servo EEPROM: it is for setup tools and the
// console, never for the control loop.
//
// beginSetup() pauses the factory: its step() does nothing until endSetup(), which switches the bus back
// to its operating baud rate and makes the servos start from a fresh reading. Every other call is
// refused (RES_SUBSYS_WRONG_MODE) outside beginSetup() / endSetup().

#include "BBError.h"
#include <stdint.h>
#include <vector>
#include <functional>

namespace bb {

struct ServoBusFound {
  uint8_t id;
  unsigned long baud;
  int model;            // model number as the servo reports it, -1 if it couldn't be read
  int family;           // bus-specific (FeetechFamily for Feetech)
  bool familyGuessed;   // model number unknown, family assumed
  const char* modelName;
};

class ServoBusSetup {
public:
  virtual ~ServoBusSetup() {}

  virtual Result beginSetup() = 0;
  virtual Result endSetup() = 0;
  virtual bool inSetup() const = 0;

  // Baud rates the servos support (and the bus can be switched to).
  virtual const std::vector<unsigned long>& supportedBauds() const = 0;
  virtual unsigned long busBaud() const = 0;
  virtual Result setBusBaud(unsigned long baud) = 0;

  // Pings IDs first..last at each baud rate (empty = all supported). progress, if given, is called
  // once per baud rate. Leaves the bus at the operating baud rate.
  virtual Result scan(std::vector<ServoBusFound>& found, const std::vector<unsigned long>& bauds = {},
                      uint8_t first = 0, uint8_t last = 253,
                      std::function<void(unsigned long baud)> progress = nullptr) = 0;
  // Is there a servo with this ID at the current bus baud rate?
  virtual bool ping(uint8_t id) = 0;

  // Refused if newID already answers. Servo objects keep their old ID: create them anew.
  virtual Result setServoID(uint8_t oldID, uint8_t newID) = 0;
  // The servo answers at the new baud rate afterwards; checked by a ping at that rate.
  virtual Result setServoBaud(uint8_t id, unsigned long baud) = 0;
  // Stores the current position as the servo's centre (RES_SUBSYS_HW_DEPENDENCY_MISSING if unsupported).
  virtual Result setCentreHere(uint8_t id) = 0;
  // Angle limits in servo degrees from the centre (EEPROM).
  virtual Result setAngleLimits(uint8_t id, float minDeg, float maxDeg) = 0;

  virtual Result readRegisters(uint8_t id, uint8_t addr, uint8_t* data, uint8_t len) = 0;
  virtual Result writeRegisters(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len) = 0;
};

}

#endif // BBSERVOBUSSETUP_H
