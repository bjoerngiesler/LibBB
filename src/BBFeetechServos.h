#if !defined(BBFEETECHSERVOS_H)
#define BBFEETECHSERVOS_H

// Feetech serial bus servos, as sold by WaveShare: STS family (ST3215, ST3215-HS, STS3032, ...) and
// SCS family (SC09 / SCS0009, ...). Both families share the packet format; they differ in register
// map, resolution and byte order (STS little endian, SCS big endian). One bus can carry both.
//
// Once per step():
//   1. replies of the read sent at the end of the previous step are collected (async mode), or
//      nothing (sync mode, see 4.);
//   2. changed settings (torque on/off, torque limit, mode) go out one servo at a time, with reply;
//   3. one SYNC WRITE per family carries goal, speed (and acceleration for STS) of the changed servos;
//   4. the status block (position, speed, load, voltage, temperature, moving, current) is read: one
//      SYNC READ per family where supported, otherwise one READ per servo. In async mode only the
//      request goes out here; in sync mode step() waits for the replies.
//
// Async mode leaves the bus free during the rest of the control cycle, but the replies must fit into
// the UART's receive buffer (ESP32: Serial1.setRxBufferSize(512) before begin(); a SAMD's 64 byte
// buffer is too small for more than two servos). Default: async on ESP32, sync elsewhere.
//
// SCS servos have a hardware speed limit but no acceleration. The factory runs the profile in software
// and sends a goal a little ahead of the trajectory together with the trajectory's speed, so the servo
// moves continuously between updates instead of in steps.
//
// Units (from Feetech's documentation and library; check on the hardware): STS 4096 steps per turn,
// 2048 = centre, speed in steps/s, acceleration in 100 steps/s^2, load 0..1000 of the maximum,
// current 6.5 mA per unit; SCS 1024 steps over 300 deg, 512 = centre, speed in steps/s.

#include "BBServoAxis.h"
#include "BBServoBusPort.h"
#include "BBServoBusSetup.h"

namespace bb {

enum FeetechFamily {
  FEETECH_STS = 0,
  FEETECH_SCS = 1,
  FEETECH_NUM_FAMILIES = 2
};

// Bits of the status byte in every reply.
enum FeetechStatus {
  FEETECH_ERR_VOLTAGE     = 1<<0,
  FEETECH_ERR_SENSOR      = 1<<1,
  FEETECH_ERR_TEMPERATURE = 1<<2,
  FEETECH_ERR_CURRENT     = 1<<3,
  FEETECH_ERR_OVERLOAD    = 1<<5
};

class FeetechServoFactory;

class FeetechServo: public ServoAxis {
public:
  FeetechFamily family() const { return family_; }
  uint16_t caps() const override;
  float load() const override { return haveStatus_ ? load_ : NAN; }
  float temperature() const override { return haveStatus_ ? temperature_ : NAN; }
  float voltage() const override { return haveStatus_ ? voltage_ : NAN; }
  float current() const override { return haveStatus_ && family_ == FEETECH_STS ? current_ : NAN; }
  bool isMoving() const override;
  uint8_t statusFlags() const { return status_; }
  int modelNumber() const { return model_; }   // -1 if not read
  int presentRaw() const { return presentRaw_; }

  // Raw steps per servo degree and the raw centre.
  float stepsPerDeg() const { return family_ == FEETECH_STS ? 4096.0f / 360.0f : 1024.0f / 300.0f; }
  int centreRaw() const { return family_ == FEETECH_STS ? 2048 : 512; }
  int maxRaw() const { return family_ == FEETECH_STS ? 4095 : 1023; }

protected:
  friend class FeetechServoFactory;
  FeetechServo(ServoFactory& f, uint8_t id, FeetechFamily fam);
  // Goal block for SYNC WRITE; returns its length (STS 7 bytes from register 41, SCS 6 from 42).
  int encodeGoal(uint8_t* buf, float dt);
  bool decodeStatus(const uint8_t* data, int len, uint32_t nowMs);
  uint16_t word(const uint8_t* p) const;
  void putWord(uint8_t* p, uint16_t v) const;

  FeetechFamily family_;
  float load_, temperature_, voltage_, current_;
  bool moving_, haveStatus_;
  uint8_t status_;
  int model_, presentRaw_;
};

class FeetechServoFactory: public ServoFactory, public ServoBusSetup {
public:
  FeetechServoFactory(ServoBusPort& port);
  const char* name() const override { return "feetech"; }

  FeetechServo* create(uint8_t id, FeetechFamily fam);
  FeetechServo* createSTS(uint8_t id) { return create(id, FEETECH_STS); }
  FeetechServo* createSCS(uint8_t id) { return create(id, FEETECH_SCS); }
  FeetechServo* feetechServo(size_t i) { return static_cast<FeetechServo*>(servo(i)); }

  // Pings every servo, reads its model number and status. Returns RES_OK if all answered;
  // servos that didn't stay in the list and are retried by step().
  Result begin() override;

  void setAsyncRead(bool yesno) { async_ = yesno; }
  bool asyncRead() const { return async_; }
  void setSyncRead(FeetechFamily fam, bool yesno) { syncRead_[fam] = yesno; }
  bool syncRead(FeetechFamily fam) const { return syncRead_[fam]; }
  // Fixed part of the reply timeout (servo's return delay + turnaround), microseconds.
  void setReplyTimeout(unsigned long us) { replyTimeoutUs_ = us; }

  // --- setup (BBServoBusSetup.h); blocking, only between beginSetup() and endSetup() ---
  ServoBusSetup* setup() override { return this; }
  bool paused() const override { return inSetup_; }
  Result beginSetup() override;
  Result endSetup() override;
  bool inSetup() const override { return inSetup_; }
  const std::vector<unsigned long>& supportedBauds() const override;
  unsigned long busBaud() const override { return port_.baud(); }
  Result setBusBaud(unsigned long baud) override;
  Result scan(std::vector<ServoBusFound>& found, const std::vector<unsigned long>& bauds = {},
              uint8_t first = 0, uint8_t last = 253,
              std::function<void(unsigned long baud)> progress = nullptr) override;
  bool ping(uint8_t id) override { return inSetup_ && busPing(id); }
  Result setServoID(uint8_t oldID, uint8_t newID) override;
  Result setServoBaud(uint8_t id, unsigned long baud) override;
  Result setCentreHere(uint8_t id) override;
  Result setAngleLimits(uint8_t id, float minDeg, float maxDeg) override;
  Result readRegisters(uint8_t id, uint8_t addr, uint8_t* data, uint8_t len) override;
  Result writeRegisters(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len) override;
  // Reads the model number and finds the family from it (unknown models: STS assumed, guessed = true).
  bool identify(uint8_t id, FeetechFamily& fam, int& model, const char*& name, bool& guessed);

  unsigned long lastStepBusUs() const { return lastBusUs_; }  // time spent on the bus in the last step

protected:
  Result stepHardware(float dt) override;
  void sendPacket(uint8_t id, uint8_t instr, const uint8_t* params, size_t len);
  // Reads one reply packet. Returns false on timeout or a bad checksum.
  bool readPacket(uint8_t& id, uint8_t& status, uint8_t* data, uint8_t maxLen, uint8_t& len, unsigned long deadline);
  // Reads one reply for id with exactly len data bytes. Returns the status byte, or -1.
  int receiveReply(uint8_t id, uint8_t* data, uint8_t len, unsigned long timeoutUs);
  unsigned long replyTimeFor(size_t bytes) const;
  bool busPing(uint8_t id);
  bool busRead(uint8_t id, uint8_t addr, uint8_t* data, uint8_t len);
  bool busWrite(uint8_t id, uint8_t addr, const uint8_t* data, uint8_t len);
  bool writeEEPROM(uint8_t id, FeetechFamily fam, uint8_t addr, const uint8_t* data, uint8_t len);
  bool writeSettings(FeetechServo* s);
  void syncWriteGoals(FeetechFamily fam, float dt);
  void requestStatus(FeetechFamily fam);   // SYNC READ request only
  void collectStatus(FeetechFamily fam);   // replies to requestStatus()
  void readStatusOneByOne(FeetechFamily fam);
  bool haveFamily(FeetechFamily fam) const;
  uint8_t statusLen(FeetechFamily fam) const { return fam == FEETECH_STS ? 15 : 11; }

  ServoBusPort& port_;
  bool async_, pending_, inSetup_;
  unsigned long operatingBaud_;
  bool syncRead_[FEETECH_NUM_FAMILIES];
  unsigned syncReadMisses_[FEETECH_NUM_FAMILIES];
  std::vector<uint8_t> pendingIDs_[FEETECH_NUM_FAMILIES];
  unsigned long replyTimeoutUs_, lastBusUs_;
  std::vector<uint8_t> tx_;
};

}

#endif // BBFEETECHSERVOS_H
