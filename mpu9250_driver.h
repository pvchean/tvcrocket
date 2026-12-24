// SPDX-License-Identifier: MIT
// ============================================================================
// mpu9250_driver.h — MPU-9250 9-DOF IMU driver for the tvdrone ESKF sketch.
//
// Wiring: ESP32 I2C bus. MPU-9250 at 0x68 (AD0 low). The AK8963 magnetometer
// is reached DIRECTLY on the bus through the MPU-9250's pass-through mode
// (INT_PIN_CFG.BYPASS_EN = 1): the internal I2C master stays disabled and the
// AK8963 appears at its own address 0x0C (RM-MPU-9250A-00 rev 1.4, §4.23 /
// Product Spec PS-MPU-9250A-01 §"I2C Sensors Auxiliary").
//
// Configuration (datasheet-verified; see docs/eskf-simulation-report.md):
//   SMPLRT_DIV  = 4    -> 1 kHz internal / (1+4) = 200 Hz sample rate
//   DLPF_CFG    = 3    -> gyro 41 Hz BW (CONFIG reg, gyro only)
//   A_DLPF_CFG  = 3    -> accel 44.8 Hz BW (ACCEL_CONFIG_2, RM 4.8; reset
//                         value 0 is 218 Hz, which aliases at 200 Hz)
//   GYRO_CONFIG = 0x18 -> +/-2000 dps (FS_SEL = 11)
//   ACCEL_CONFIG= 0x18 -> +/-16 g   (FS_SEL = 11; noise density is
//                                     range-independent per RM DLPF table)
//   PWR_MGMT_1  = 0x01 -> clock = PLL with gyro Z reference (auto, no suspend)
//   INT_PIN_CFG = 0x02 -> BYPASS_EN: AK8963 visible on the host bus
//   AK8963 CNTL1= 0x02 -> 14-bit (0.6 uT/LSB), continuous measurement mode 1
//                          (MODE=0010 -> 8 Hz ODR); fuse ASAX/Y/Z applied.
// ============================================================================
#pragma once

#include <Arduino.h>
#include <Wire.h>

namespace drv {

// ------------------------------------------------------------ MPU-9250 ----
constexpr uint8_t kMpuAddr     = 0x68;  // 7-bit, AD0 low
constexpr uint8_t kRegSmplrt   = 0x19;
constexpr uint8_t kRegConfig   = 0x1A;
constexpr uint8_t kRegGyroCfg  = 0x1B;
constexpr uint8_t kRegAccelCfg = 0x1C;
constexpr uint8_t kRegAccelCfg2 = 0x1D;
constexpr uint8_t kRegUserCtrl = 0x6A;  // I2C_MST_EN etc. (kept at 0)
constexpr uint8_t kRegIntPin   = 0x37;
constexpr uint8_t kRegAccel    = 0x3B;  // burst: X H/L, Y H/L, Z H/L (6 B)
constexpr uint8_t kRegTemp     = 0x41;  // 2 B
constexpr uint8_t kRegGyro     = 0x43;  // burst: X H/L, Y H/L, Z H/L (6 B)
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegWhoAmI   = 0x75;
constexpr uint8_t kMpuWhoAmI   = 0x71;

// Full-scale / 32768 scale factors.
constexpr float kAccelLsbMs2 = 16.0f * 9.80665f / 32768.0f;        // m/s^2
constexpr float kGyroLsbRps  = 2000.0f * 0.017453292519943295f / 32768.0f;  // rad/s

// --------------------------------------------------------------- AK8963 ---
constexpr uint8_t kAkAddr      = 0x0C;  // on the bus (bypass mode)
constexpr uint8_t kAkRegWia    = 0x00;
constexpr uint8_t kAkRegSt1    = 0x02;  // bit0 DRDY, bit1 DOR
constexpr uint8_t kAkRegData   = 0x03;  // HXL..HZH, little endian
constexpr uint8_t kAkRegCntl1  = 0x0A;  // [4]=Mscale, [3:0]=MODE
constexpr uint8_t kAkRegSt2    = 0x09;  // read to end a data-read session
constexpr uint8_t kAkRegAsax   = 0x10;  // 0x10..0x12 sensitivity adjustment
constexpr uint8_t kAkWhoAmI    = 0x48;
constexpr float   kAkLsbTesla  = 0.6e-6f;  // 14-bit mode
// CNTL1 modes (AK8963 datasheet 8.3.6):
constexpr uint8_t kAkModeOff   = 0x00;  // power-down; needed between modes
constexpr uint8_t kAkModeFuse   = 0x0F;  // fuse ROM access (MODE=1111)
constexpr uint8_t kAkModeCont8 = 0x02;  // continuous measurement mode 1: 8 Hz

// ----------------------------------------------------------------- class --
class MPU9250 {
 public:
  // Init I2C bus + MPU-9250 registers. false => WHO_AM_I mismatch / NACK.
  bool begin(int sda, int scl, uint32_t hz = 400000) {
    Wire.begin(sda, scl, hz);
    writeReg(kRegPwrMgmt1, 0x01);  // wake, PLL via gyro Z (CLKSEL=0x01)
    delay(10);
    writeReg(kRegUserCtrl, 0x00);  // I2C master off, FIFO/DMP off (bypass)
    writeReg(kRegSmplrt, 0x04);    // 200 Hz output rate
    writeReg(kRegConfig, 0x03);    // gyro DLPF 41 Hz
    writeReg(kRegGyroCfg, 0x18);   // +/-2000 dps
    writeReg(kRegAccelCfg, 0x18);  // +/-16 g
    writeReg(kRegAccelCfg2, 0x03); // accel DLPF 44.8 Hz
    writeReg(kRegIntPin, 0x02);    // BYPASS_EN: AK8963 on the host bus
    delay(5);
    ok_ = readReg(kRegWhoAmI) == kMpuWhoAmI;
    return ok_;
  }

  // Init AK8963 (pass-through must be enabled by begin()). Reads the fuse
  // sensitivity values and starts 14-bit continuous 8 Hz mode.
  bool beginMag() {
    if (!ok_) return false;
    if (readAkReg(kAkRegWia) != kAkWhoAmI) return false;
    // Fuse read mode: CNTL1=0x0F, then ASAX/Y/Z at 0x10..0x12.
    writeAkReg(kAkRegCntl1, kAkModeOff);
    delay(1);
    writeAkReg(kAkRegCntl1, kAkModeFuse);
    delay(10);
    uint8_t asa[3] = {128, 128, 128};
    if (readAkBurst(kAkRegAsax, asa, 3)) {
      for (int i = 0; i < 3; ++i)
        asaScale_[i] = (float(asa[i]) - 128.0f) / 256.0f + 1.0f;
    }
    writeAkReg(kAkRegCntl1, kAkModeOff);
    delay(1);
    writeAkReg(kAkRegCntl1, kAkModeCont8);  // 14-bit, continuous 8 Hz
    delay(10);
    magOk_ = true;
    return true;
  }

  bool ready() const { return ok_; }
  bool magReady() const { return magOk_; }

  // Burst-read accel + gyro in one transaction (0x3B..0x48, 14 bytes).
  // Outputs: accel [m/s^2], gyro [rad/s], both in the chip accel/gyro frame.
  // false on short read.
  bool readImu(float accel[3], float gyro[3]) {
    uint8_t raw[14];
    if (!readBurst(kMpuAddr, kRegAccel, raw, 14)) return false;
    for (int i = 0; i < 3; ++i) {
      int16_t a = int16_t((uint16_t(raw[2 * i]) << 8) | raw[2 * i + 1]);
      accel[i] = a * kAccelLsbMs2;
      int16_t g = int16_t((uint16_t(raw[8 + 2 * i]) << 8) | raw[9 + 2 * i]);
      gyro[i] = g * kGyroLsbRps;
    }
    return true;  // raw[4..7] = temperature, unused
  }

  // Read magnetometer [Tesla], returned in the chip ACCEL/GYRO frame. The AK8963
  // die is rotated in the package (PS-MPU-9250A-01 fig. 4 and 5):
  // accel x = mag y, accel y = mag x, accel z = -mag z.
  // false if not data-ready,
  // overrun, overflow, or NACK. Caller gates on the 8 Hz DRDY.
  bool readMag(float mag[3]) {
    uint8_t b[8];  // ST1 + 6 data + ST2 (ST2 read ends the data session)
    if (!readBurst(kAkAddr, kAkRegSt1, b, 8)) return false;
    if (!(b[0] & 0x01)) return false;        // DRDY: no new data
    if (b[0] & 0x02) return false;           // DOR: data overrun
    if (b[7] & 0x08) return false;           // ST2.HOFL: sensor overflow
    float ak[3];
    for (int i = 0; i < 3; ++i) {
      int16_t v = int16_t((uint16_t(b[2 + 2 * i]) << 8) | b[1 + 2 * i]);
      ak[i] = v * kAkLsbTesla * asaScale_[i];  // little endian (LSB first)
    }
    mag[0] = ak[1];
    mag[1] = ak[0];
    mag[2] = -ak[2];
    return true;
  }

 private:
  bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(kMpuAddr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
  }
  uint8_t readReg(uint8_t reg) {
    Wire.beginTransmission(kMpuAddr);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(kMpuAddr, (uint8_t)1);
    return Wire.available() ? (uint8_t)Wire.read() : 0xFF;
  }
  bool writeAkReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(kAkAddr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
  }
  uint8_t readAkReg(uint8_t reg) {
    Wire.beginTransmission(kAkAddr);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom(kAkAddr, (uint8_t)1);
    return Wire.available() ? (uint8_t)Wire.read() : 0xFF;
  }
  bool readBurst(uint8_t addr, uint8_t reg, uint8_t* out, uint8_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.endTransmission(false);
    if (Wire.requestFrom(addr, n) != (int)n) return false;
    for (uint8_t i = 0; i < n; ++i) out[i] = (uint8_t)Wire.read();
    return Wire.available() == 0;
  }
  bool readAkBurst(uint8_t reg, uint8_t* out, uint8_t n) {
    return readBurst(kAkAddr, reg, out, n);
  }

  bool ok_ = false;
  bool magOk_ = false;
  float asaScale_[3] = {1.0f, 1.0f, 1.0f};
};

}  // namespace drv