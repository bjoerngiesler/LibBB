#include "BBIMU.h"

#include <LibBB.h>
#include <Wire.h>

#include <vector>
#include <limits.h>

// Datasheet sensitivities for the ranges set in begin(). Not full scale / 32768: for the gyro that would be 61 mdps,
// 12.8% too low (which is what Adafruit_LSM6DS::readGyroscope() did).
static const float GYRO_DPS_PER_LSB = 0.070f;     // +-2000 dps
static const float ACCEL_G_PER_LSB = 0.000122f;   // +-4 g
static const uint8_t MAX_FAILED_READS = 10;       // in a row, ~100 ms, then the IMU counts as gone until it answers again
static const uint8_t RESET_FAILED_READS = 3;      // in a row, then the I2C bus is reset
static const float MAX_FILTER_STEP = 0.02f;       // s, longer intervals are integrated in several steps
static const float MAX_FILTER_GAP = 0.5f;         // s, longer pauses (self test) are cut to this
// ISM330DHCX registers (datasheet DS13012). Talked to directly; the Adafruit library cost ~4 KB of flash.
static const uint8_t REG_WHO_AM_I = 0x0F, CHIP_ID = 0x6B;
static const uint8_t REG_CTRL1_XL = 0x10, CTRL1_XL_104HZ_4G = 0x48;  // ODR 0100 = 104 Hz, FS 10 = +-4 g
static const uint8_t REG_CTRL2_G = 0x11, CTRL2_G_104HZ_2000DPS = 0x4C; // ODR 0100 = 104 Hz, FS 11 = +-2000 dps
static const uint8_t REG_CTRL3_C = 0x12, CTRL3_C_BDU_IFINC = 0x44, CTRL3_C_SW_RESET = 0x01;
static const uint8_t REG_STATUS = 0x1E, STATUS_XLDA = 0x01, STATUS_GDA = 0x02;
static const uint8_t REG_OUT_TEMP_L = 0x20, REG_OUTX_L_G = 0x22;
static const float CALIB_MAX_SPREAD_DPS = 5.0f;   // more than this between samples: the droid was moved

bb::IMUControlInput::IMUControlInput(IMU& imu, IMUControlInput::ProbeType pt, bool inverse): filter_(100.0f, 100.0f), imu_(imu) {
  pt_ = pt;
  bias_ = 0;
  deadband_ = 0;
  inv_ = inverse;
}

bb::Result bb::IMUControlInput::update() {
  // IMU update() is manually called in main droid step() function, so we don't do it here
  return RES_OK;
}

float bb::IMUControlInput::present() {
  float p, r, h;
  if(imu_.getFilteredPRH(p, r, h) == false) return 0.0f;
  
  float retval=0;

  switch(pt_) {
  case IMU_PITCH:
    retval = filter_.filter(p-bias_);
    break;
  case IMU_ROLL:
    retval = filter_.filter(r-bias_);
    break;
  case IMU_HEADING:
    retval = filter_.filter(h-bias_);
    break;
  }

  if(fabsf(retval) < fabsf(deadband_)) return 0.0f;
  if(inv_) return -retval;
  return retval;
}

void bb::IMUControlInput::setFilterCutoff(float frequency) {
  filter_.setCutoff(frequency);
}

bb::IMU::IMU() {
  available_ = false;
  calP_ = calR_ = calH_ = 0.0f;
  calX_ = calY_ = calZ_ = 0.0f;
  lastP_ = lastR_ = lastH_ = 0.0f;
  lastX_ = lastY_ = lastZ_ = 0.0f;
  intRunning_ = false;
  rot_ = ROTATE_0;
}

bool bb::IMU::begin(uint8_t addr) {
  if(available_) return true;

  addr_ = addr;

  // Check whether we exist
  int err;
  Wire.beginTransmission(addr_);
  err = Wire.endTransmission();
  if(err != 0) {
    Console::console.printfBroadcast("Wire.endTransmission() returns error %d while detecting IMU at 0x%x\n", err, addr_);
    available_ = false;
    return false;
  }

  uint8_t id = 0;
  if(!readRegs(REG_WHO_AM_I, &id, 1) || id != CHIP_ID) {
    Console::console.printfBroadcast("IMU at 0x%x: chip ID 0x%x, expected 0x%x\n", addr_, id, CHIP_ID);
    return false;
  }

  // Software reset, as the Adafruit library did: registers back to their defaults, then our settings.
  writeReg(REG_CTRL3_C, CTRL3_C_SW_RESET);
  for(int i=0; i<10; i++) {
    uint8_t ctrl3 = CTRL3_C_SW_RESET;
    delay(1);
    if(readRegs(REG_CTRL3_C, &ctrl3, 1) && !(ctrl3 & CTRL3_C_SW_RESET)) break;
  }

  if(!configure()) {
    Console::console.printfBroadcast("IMU setup at 0x%x failed!\n", addr_);
    return false;
  }
  dataRate_ = 104.0f;
  Runloop::runloop.setCycleTimeMicros(1000000/dataRate_);
  madgwick_.begin(dataRate_);

  available_ = true;
  started_ = true;
  return true;
}

// The *_PER_LSB constants depend on these ranges. Block data update: the low and high byte of a value come from
// the same sample. Register address increment for the burst reads.
bool bb::IMU::configure() {
  return writeReg(REG_CTRL3_C, CTRL3_C_BDU_IFINC) &&
         writeReg(REG_CTRL1_XL, CTRL1_XL_104HZ_4G) &&
         writeReg(REG_CTRL2_G, CTRL2_G_104HZ_2000DPS);
}

bool bb::IMU::writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool bb::IMU::readRegs(uint8_t reg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  if(Wire.endTransmission(false) != 0) return false;
  if(Wire.requestFrom((int)addr_, (int)len) != len) return false;
  for(uint8_t i=0; i<len; i++) buf[i] = Wire.read();
  return true;
}

bool bb::IMU::dataReady() {
  uint8_t status = 0;
  return readRegs(REG_STATUS, &status, 1) && (status & (STATUS_XLDA | STATUS_GDA));
}

bool bb::IMU::retry() {
  if(!started_ || millis() - lastRetryMs_ < RETRY_MS) return false;
  lastRetryMs_ = millis();

  float p, r, h, x, y, z;
  if(!readSample(p, r, h, x, y, z)) {
    resetBus();
    return false;
  }

  configure();                          // in case it lost power; this sample isn't used
  if(isnan(madgwick_.getPitch()) || isnan(madgwick_.getRoll()) || isnan(madgwick_.getYaw())) madgwick_ = Madgwick();
  failedReads_ = 0;
  lastUpdateMicros_ = 0;                // the filter goes on from its last angles, without bridging the gap
  available_ = true;
  Console::console.printfBroadcast("IMU: back after %lu ms\n", millis() - lostMs_);
  return true;
}

bool bb::IMU::readSample(float& p, float& r, float& h, float& x, float& y, float& z) {
  uint8_t buf[12];                      // gyro x, y, z, then accel x, y, z; 16 bit, low byte first

  Wire.beginTransmission(addr_);
  Wire.write(REG_OUTX_L_G);
  readError_ = READ_NO_ANSWER;
  if(Wire.endTransmission(false) != 0) { failedReadsTotal_++; return false; }
  readError_ = READ_SHORT;
  if(Wire.requestFrom((int)addr_, (int)sizeof(buf)) != sizeof(buf)) { failedReadsTotal_++; return false; }
  readError_ = READ_OK;
  for(uint8_t& b: buf) b = Wire.read();

  int16_t raw[6];
  for(int i=0; i<6; i++) raw[i] = (int16_t)(buf[2*i] | (buf[2*i+1] << 8));

  p = raw[0] * GYRO_DPS_PER_LSB;
  r = raw[1] * GYRO_DPS_PER_LSB;
  h = raw[2] * GYRO_DPS_PER_LSB;
  x = raw[3] * ACCEL_G_PER_LSB;
  y = raw[4] * ACCEL_G_PER_LSB;
  z = raw[5] * ACCEL_G_PER_LSB;
  return true;
}

// The SAMD core refuses every transfer at once while it takes the bus for busy, for example after a missed stop
// condition: the IMU isn't even asked, and nothing ends that. Likewise a chip that was interrupted in the middle of a
// byte can hold SDA low until it gets the missing clock pulses. So: up to 9 pulses, a stop, and start the bus again.
void bb::IMU::resetBus() {
#if defined(ARDUINO_ARCH_SAMD)
  bool busy = PERIPH_WIRE.isBusBusyWIRE();
  Wire.end();
  pinMode(PIN_WIRE_SCL, INPUT_PULLUP);
  pinMode(PIN_WIRE_SDA, INPUT_PULLUP);
  delayMicroseconds(5);
  bool sdaLow = digitalRead(PIN_WIRE_SDA) == LOW, sclLow = digitalRead(PIN_WIRE_SCL) == LOW;
  // Open drain by hand: low = output, high = input with pull-up. digitalWrite() goes first, so it never drives high.
  for(int i=0; i<9 && digitalRead(PIN_WIRE_SDA) == LOW; i++) {
    digitalWrite(PIN_WIRE_SCL, LOW); pinMode(PIN_WIRE_SCL, OUTPUT);
    delayMicroseconds(5);
    pinMode(PIN_WIRE_SCL, INPUT_PULLUP);
    delayMicroseconds(5);
  }
  digitalWrite(PIN_WIRE_SDA, LOW); pinMode(PIN_WIRE_SDA, OUTPUT);   // stop: SDA rises while SCL is high
  delayMicroseconds(5);
  pinMode(PIN_WIRE_SDA, INPUT_PULLUP);
  delayMicroseconds(5);
  Wire.begin();
  Wire.setClock(busClock_);

  busResets_++;
  if(lastResetLogMs_ == 0 || millis() - lastResetLogMs_ > 1000) {
    lastResetLogMs_ = millis();
    Console::console.printfBroadcast("IMU: read failed (%s%s%s%s), I2C bus reset (%lu so far)\n",
      readError_ == READ_SHORT ? "no data" : "no answer", busy ? ", bus busy" : "", sdaLow ? ", SDA low" : "",
      sclLow ? ", SCL low" : "", busResets_);
  }
#endif
}

bool bb::IMU::update(bool block) {
  if(!available_) {
    retry();
    return false;                       // samples again from the next cycle
  }

  int timeout = 3;
  if(block == true) {
    while(!dataReady()) {
      if(timeout < 0) {
        return false;
      }
      timeout--;
      delayMicroseconds(1);
    }
  }
  
  float prevP = lastP_, prevR = lastR_, prevH = lastH_;

  // A failed read leaves the last values and the filter alone; the next good one covers the gap (dt below).
  if(!readSample(lastP_, lastR_, lastH_, lastX_, lastY_, lastZ_)) {
    if(++failedReads_ % RESET_FAILED_READS == 0) resetBus();
    if(failedReads_ >= MAX_FAILED_READS) {
      dropouts_++;
      Console::console.printfBroadcast("IMU: %d failed reads in a row, trying again every %lu ms\n", failedReads_, RETRY_MS);
      available_ = false;
      lostMs_ = lastRetryMs_ = millis();
    }
    return false;
  }
  failedReads_ = 0;

  // The filter integrates the rates over its time step. A fixed 1/dataRate_ lost angle whenever the loop ran late
  // (a 15 ms cycle counted as 9.6 ms): D-O's heading came out 7-26% short in turns. So: the time that really
  // passed since the last update (the gyro reading is the current rate, held over that interval).
  // Blocking calls in the loop (D-O's SD card check: ~235 ms) are bridged in small steps, with the rate interpolated
  // between the samples before and after; cutting them short lost up to 20 deg of heading each in a fast turn.
  unsigned long now = micros();
  float dt = 1.0f / dataRate_;
  if(lastUpdateMicros_ != 0) dt = constrain((now - lastUpdateMicros_) / 1e6f, 0.001f, MAX_FILTER_GAP);
  lastUpdateMicros_ = now;

  int steps = (int)ceilf(dt / MAX_FILTER_STEP);
  madgwick_.begin(steps / dt);          // begin() only sets the time step
  for(int i=1; i<=steps; i++) {
    float f = float(i) / steps;         // 1 for the last (usually only) step: the current rate
    madgwick_.updateIMU(prevP + f*(lastP_-prevP) + calP_, prevR + f*(lastR_-prevR) + calR_, prevH + f*(lastH_-prevH) + calH_,
                        lastX_, lastY_, lastZ_);
  }

  return true;
}

bool bb::IMU::getFilteredPRH(float &p, float &r, float &h) {
  if(!available_) return false;

  // Madgwick filter switches axes
  r = madgwick_.getPitch();
  p = madgwick_.getRoll();
  h = madgwick_.getYaw();
  float temp;

  switch(rot_) {
    case ROTATE_90: temp = r; r = p; p = -temp; break;
    case ROTATE_180: r = -r; p = -p; break;
    case ROTATE_270: temp = r; r = -p; p = temp; break;    
    case ROTATE_0: 
    default:
    break;
  }

  if(isnan(p) || isnan(r) || isnan(h)) {
    Console::console.printfBroadcast("IMU returns NAN!!!\n");
    available_ = false;
    lostMs_ = lastRetryMs_ = millis();
    p = 0; r = 0; h = 0;
  }

  return true;
}

bool bb::IMU::getGyroMeasurement(float& p, float& r, float& h, bool calibrated) {
  if(!available_) return false;

  p = lastP_; r = lastR_; h = lastH_;
  if(calibrated) {
    p += calP_;
    r += calR_;
    h += calH_;
  }
  float temp;

  switch(rot_) {
    case ROTATE_90: temp = r; r = p; p = -temp; break;
    case ROTATE_180: r = -r; p = -p; break;
    case ROTATE_270: temp = r; r = -p; p = temp; break;    
    case ROTATE_0: 
    default:
    break;
  }

  return true;
}

bool bb::IMU::getAccelMeasurement(float &x, float &y, float &z, bool calibrated) {
  if(!available_) return false;

  x = lastX_; y = lastY_; z = lastZ_;
  if(calibrated) {
    x += calX_; y += calY_; z += calZ_;
  }
  float temp;
  
  switch(rot_) {
    case ROTATE_90: temp = x; x = y; y = -temp; break;
    case ROTATE_180: x = -x; y = -y; break;
    case ROTATE_270: temp = x; x = -y; y = temp; break;    
    case ROTATE_0: 
    default:
    break;
  }

  return true;
}

bool bb::IMU::getGravCorrectedAccel(float& ax, float& ay, float& az) {
  if(!available_) return false;
  float p, r, h, gravx, gravy, gravz;
  getAccelMeasurement(ax, ay, az);
  getFilteredPRH(p, r, h);
  bb::transformVector(0, 0, 1, p, r, h, gravx, gravy, gravz, true);
  ax -= gravx;
  ay -= gravy;
  az -= gravz;
  return true;
}


bool bb::IMU::calibrate(ConsoleStream *stream, int milliseconds, int step) {
  if(!available_) return false;

  float avgR = 0.0f, avgP = 0.0f, avgH = 0.0f, avgX = 0.0f, avgY = 0.0f, avgZ = 0.0f;
  float minRate[3] = {1e9f, 1e9f, 1e9f}, maxRate[3] = {-1e9f, -1e9f, -1e9f};
  int count = 0, failed = 0;

  for(int ms = milliseconds; ms>0; ms -= step) {
    float rate[3], x, y, z;             // rate: pitch, roll, heading
    if(readSample(rate[0], rate[1], rate[2], x, y, z)) {
      avgP += rate[0]; avgR += rate[1]; avgH += rate[2];
      avgX += x; avgY += y; avgZ += z;
      for(int i=0; i<3; i++) {
        if(rate[i] < minRate[i]) minRate[i] = rate[i];
        if(rate[i] > maxRate[i]) maxRate[i] = rate[i];
      }
      count++;
    } else {
      failed++;
    }
    delay(step);
  }

  if(count == 0 || failed > count) {
    Console::console.printfBroadcast("IMU calibration failed: %d of %d reads failed\n", failed, count+failed);
    return false;                       // keeps the previous calibration
  }

  avgP /= count; avgR /= count; avgH /= count;
  avgX /= count; avgY /= count; avgZ /= count;
  avgZ -= 1.0f;

  float spread = 0.0f;
  for(int i=0; i<3; i++) if(maxRate[i] - minRate[i] > spread) spread = maxRate[i] - minRate[i];
  if(spread > CALIB_MAX_SPREAD_DPS) {
    Console::console.printfBroadcast("IMU moved during calibration (rates vary by %.1f deg/s), heading may drift\n", spread);
  }

  uint8_t tbuf[2] = {0, 0};             // 256 per degree, 0 = 25 deg C
  float temp = readRegs(REG_OUT_TEMP_L, tbuf, 2) ? 25.0f + int16_t(tbuf[0] | (tbuf[1] << 8)) / 256.0f : NAN;

  if(stream) {
    stream->printf("Calib finished (%d cycles, temp %.1f°C, rates vary by %.2f deg/s)\n", count, temp, spread);
    stream->printf("P=%.6f R=%.6f H=%.6f X=%.6f Y=%.6f Z=%.6f\n", avgP, avgR, avgH, avgX, avgY, avgZ);
  }

  calP_ = -avgP; calR_ = -avgR; calH_ = -avgH;
  calX_ = -avgX; calY_ = -avgY; calZ_ = -avgZ;

  return true;
}

bb::IMUState bb::IMU::getIMUState() {
  bb::IMUState imuState;
  if(!available_) {
    imuState.errorState = ERROR_NOT_PRESENT;
    return imuState;
  }

  imuState.errorState = ERROR_OK;
  imuState.p = madgwick_.getPitch();
  imuState.r = madgwick_.getRoll();
  imuState.h = madgwick_.getYaw();
  imuState.dp = lastP_;
  imuState.dr = lastR_;
  imuState.dh = lastH_;
  imuState.ax = lastX_;
  imuState.ay = lastY_;
  imuState.az = lastZ_;

  return imuState;
}
