#if !defined(BBIMU_H)
#define BBIMU_H

#include "BBConsole.h"
#include "BBControllers.h"
#include "BBLowPassFilter.h"
#include "BBPacket.h"

#include <math.h>
#include <MadgwickAHRS.h>
#include <Wire.h>

namespace bb {

class IMU;

class IMUControlInput: public bb::ControlInput {
public:
  typedef enum {
    IMU_PITCH,
    IMU_ROLL,
    IMU_HEADING
  } ProbeType;

  IMUControlInput(IMU& imu, ProbeType pt, bool inverse = false);
  float present();
  Result update();

  void setFilterCutoff(float frequency);
  void setBias(float bias) { bias_ = bias; }
  void setDeadband(float deadband) { deadband_ = deadband; }
protected:
  ProbeType pt_;
  bb::LowPassFilter filter_;
  float bias_, deadband_;
  IMU& imu_;
  bool inv_;
};


class IMU {
public:
  IMU();

  bool begin(uint8_t addr);
  bool available() { return available_; }
  //! The I2C clock to set again after a bus reset, if it isn't the Arduino default of 100 kHz (SAMD only)
  void setBusClock(uint32_t hz) { busClock_ = hz; }
  //! Since the start: failed reads, bus resets because of them, and dropouts (available() went false)
  unsigned long failedReadsTotal() { return failedReadsTotal_; }
  unsigned long busResets() { return busResets_; }
  unsigned long dropouts() { return dropouts_; }
  bool calibrate(ConsoleStream *stream=NULL, int milliseconds = 2000, int step = 10);

  bool getGyroMeasurement(float& dp, float& dr, float& dh, bool calibrated=true);
  bool getAccelMeasurement(float& ax, float& ay, float& az, bool calibrated=true);
  bool getGravCorrectedAccel(float& ax, float& ay, float& az);
  float dataRate() { return dataRate_; }

  //! Read a sample and update the filter; call it every cycle. Also while !available(): after a dropout it looks for
  //! the IMU every RETRY_MS, and available() becomes true again once it answers.
  virtual bool update(bool block=false);
  bool getFilteredPRH(float& p, float& r, float& h);

  IMUState getIMUState();

  enum RotationAroundZ {
    ROTATE_0,
    ROTATE_90,
    ROTATE_180,
    ROTATE_270
  };
  void setRotationAroundZ(RotationAroundZ rot) { rot_ = rot; }

private:  
  //! Read one sample, uncalibrated and in sensor axes: rates in deg/s, acceleration in g. The only place that scales
  //! raw values. Returns false, with the arguments untouched, if the bus read fails.
  bool readSample(float& p, float& r, float& h, float& x, float& y, float& z);

  bool configure();                     // ranges and data rates
  bool writeReg(uint8_t reg, uint8_t value);
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t len);
  bool dataReady();                     // gyro or accelerometer has a new sample
  bool retry();                         // after a dropout, see update()
  void resetBus();                      // frees a stuck I2C bus, logs why the read failed (SAMD only)

  static constexpr unsigned long RETRY_MS = 100;

  Madgwick madgwick_;
  bool available_;
  float calR_, calP_, calH_, calX_, calY_, calZ_;
  float lastR_, lastP_, lastH_;
  float lastX_, lastY_, lastZ_;
  float intR_, intP_, intH_;
  int intNum_;
  float dataRate_;
  int32_t intLastTS_;
  bool intRunning_ = false;
  unsigned long lastUpdateMicros_ = 0;  // for the filter's time step (see update())
  uint8_t addr_;
  uint8_t failedReads_ = 0;             // in a row (see update())
  bool started_ = false;                // begin() succeeded once
  unsigned long lostMs_ = 0, lastRetryMs_ = 0;
  enum ReadError { READ_OK, READ_NO_ANSWER, READ_SHORT } readError_ = READ_OK; // why the last read failed
  uint32_t busClock_ = 100000;
  unsigned long failedReadsTotal_ = 0, busResets_ = 0, dropouts_ = 0, lastResetLogMs_ = 0;
  
  RotationAroundZ rot_;
};

}; // namespace bb
#endif // BBIMU_H
