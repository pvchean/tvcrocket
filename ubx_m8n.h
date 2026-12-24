// SPDX-License-Identifier: MIT
// ============================================================================
// ubx_m8n.h — minimal u-blox UBX parser for the NEO-M8N (tvdrone ESKF sketch).
//
// Protocol per u-blox "UBX-15031086" (NEO-M8 GPS.Research):
//   frame = B5 62 <class> <id> <len_lo> <len_hi> <payload...> <ck_a> <ck_b>
//   Fletcher-8 (CK_A/CK_B) accumulates class, id, len, payload.
//
// Only two message directions are implemented:
//   RX: UBX-NAV-PVT (0x01 0x07, 92-byte payload) — position/velocity/fix.
//   TX: UBX-CFG-MSG (0x06 0x01) — request NAV-PVT at startup, because some
//       modules ship with UBX output disabled (ArduPilot bootstrap pattern).
//
// NAV-PVT field offsets verified against the ArduPilot AP_GPS_UBLOX packed
// struct and the UBX protocol description:
//   itow@0 u4 | year@4 u2 | month@6 day@7 hour@8 min@9 sec@10 u1
//   valid@11 i1  (date/time/declination validity — NOT fix validity!)
//   tAcc@12 u4 | nano@16 i4 | fixType@20 i1 | flags@21 u1 | flags2@22 u1
//   numSV@23 u1 | lon@24 i4 | lat@28 i4 (1e-7 deg) | height@32 i4 | hMSL@36 i4
//   (mm) | hAcc@40 u4 | vAcc@44 u4 (mm) | velN/E/D@48/52/56 i4 (mm/s)
//   gSpeed@60 u4 | headMot@64 u4 | sAcc@68 u4 | ... pDOP@76 u2 (unused)
//
// Fix gating: use fixType 3 or 4 (3D; a 2D fix has no measured
// altitude) AND flags bit0 (gnssFixOK = "valid
// fix within DOP & accuracy masks"). Do NOT use `valid`@11 for that.
// ============================================================================
#pragma once

#include <Arduino.h>

namespace ubx {

constexpr uint8_t kSync1 = 0xB5;
constexpr uint8_t kSync2 = 0x62;

constexpr uint8_t kClassNav    = 0x01;
constexpr uint8_t kIdNavPvt    = 0x07;
constexpr uint8_t kNavPvtLen   = 92;
constexpr uint8_t kClassCfg    = 0x06;
constexpr uint8_t kIdCfgMsg    = 0x01;

constexpr size_t kMaxPayload = 96;  // NAV-PVT (92) + margin

// Decoded NAV-PVT (fields used by the ESKF + fix diagnostics).
struct NavPvt {
  uint16_t year;
  uint8_t month, day, hour, minute, second;
  uint8_t fixType;    // 0=none 1=DR 2=2D 3=3D 4=GNSS+DR 5=time only
  uint8_t flags;      // bit0 = gnssFixOK
  uint8_t numSV;
  int32_t lon, lat;   // 1e-7 degrees
  int32_t hMSL;       // mm above mean sea level
  uint32_t hAcc, vAcc;  // mm
  uint32_t sAcc;        // mm/s
  int32_t velN, velE, velD;  // mm/s (NED)
  bool fixOk() const { return (fixType == 3 || fixType == 4) && (flags & 0x01); }
};

// Byte-stream UBX parser. Feed every received byte; when a complete NAV-PVT
// frame passes the checksum, pvt_ is updated and pvtReady() returns true once.
class Parser {
 public:
  // Parse one byte. Returns true iff a fresh NAV-PVT frame was decoded.
  bool feed(uint8_t b);
  bool pvtReady() const { return pvtReady_; }
  const NavPvt& pvt() const { return pvt_; }
  void clearPvt() { pvtReady_ = false; }

  // Build+send UBX-CFG-MSG {class, id, rate} over `serial` (requesting a
  // message every `rate`-th navigation cycle; rate=1 => every cycle).
  static bool sendCfgMsg(Stream& serial, uint8_t cls, uint8_t id, uint8_t rate);

  // Build+send UBX-CFG-PRT for UART1: 8N1, `baud`, UBX in/out only (NMEA off).
  static bool sendCfgPrtUart1(Stream& serial, uint32_t baud);

  // Build+send UBX-CFG-RATE: measRate ms between GNSS measurements, one nav
  // solution per measurement, UTC time reference (payload: 3 x u16 LE).
  static bool sendCfgRate(Stream& serial, uint16_t measRateMs);

 private:
  // State names must not repeat the kSync1/kSync2 byte constants above: inside
  // the class they would hide them.
  enum State : uint8_t { kStSync1, kStSync2, kStClass, kStId, kStLenLo,
                         kStLenHi, kStPay, kStCkA, kStCkB };

  void decodePvt_();  // decode pay_[0..kNavPvtLen-1] into pvt_

  State st_ = kStSync1;
  uint8_t cls_ = 0, id_ = 0, lenLo_ = 0, lenHi_ = 0;
  uint8_t payLen_ = 0;         // validated payload length for this frame
  size_t payIdx_ = 0;
  uint8_t pay_[kMaxPayload];
  uint8_t ckA_ = 0, ckB_ = 0, ckExpA_ = 0;  // running Fletcher + expected CK_A
  NavPvt pvt_{};
  bool pvtReady_ = false;
};

// ------------------------------------------------------------- impl ------
// Build+send UBX-CFG-MSG {class, id, rate}: request a message every `rate`-th
// navigation cycle (rate=1 => every cycle). Frame: B5 62 06 01 03 00 cls id
// rate CK_A CK_B; Fletcher over class..payload.
inline bool Parser::sendCfgMsg(Stream& serial, uint8_t cls, uint8_t id,
                               uint8_t rate) {
  uint8_t frame[11] = {kSync1, kSync2, kClassCfg, kIdCfgMsg,
                       0x03, 0x00, cls, id, rate, 0, 0};
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 9; ++i) {  // class, id, len, payload
    a = (uint8_t)(a + frame[i]);
    b = (uint8_t)(b + a);
  }
  frame[9] = a;
  frame[10] = b;
  return serial.write(frame, sizeof(frame)) == (int)sizeof(frame);
}

// UBX-CFG-RATE (0x06 0x08): payload measRate(u2) | navRate(u2) | timeref(u2).
// navRate=1 -> one nav solution per measurement; timeref=0 -> UTC.
// (Layout per UBX-13003221 32.10.27 and ArduPilot ubx_cfg_nav_rate.)
inline bool Parser::sendCfgRate(Stream& serial, uint16_t measRateMs) {
  uint8_t frame[13] = {kSync1, kSync2, kClassCfg, 0x08,
                       0x06, 0x00,
                       (uint8_t)(measRateMs & 0xFF), (uint8_t)(measRateMs >> 8),
                       0x01, 0x00,  // navRate = 1
                       0x00, 0x00}; // timeref = UTC
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 11; ++i) {  // class, id, len, payload (6 B)
    a = (uint8_t)(a + frame[i]);
    b = (uint8_t)(b + a);
  }
  frame[11] = a;
  frame[12] = b;
  return serial.write(frame, sizeof(frame)) == (int)sizeof(frame);
}

// UBX-CFG-PRT (0x06 0x00), 20-byte UART payload per UBX-13003221 32.11.23.2:
// portID(u1)=1 | res | txReady(x2) | mode(x4) | baudRate(u4) | inProtoMask(x2) |
// outProtoMask(x2) | flags(x2) | res(2). mode 0x08C0 = 8 bit, no parity, 1 stop.
inline bool Parser::sendCfgPrtUart1(Stream& serial, uint32_t baud) {
  uint8_t frame[28] = {kSync1, kSync2, kClassCfg, 0x00, 20, 0,
                       1, 0, 0, 0, 0xC0, 0x08, 0, 0,
                       (uint8_t)baud, (uint8_t)(baud >> 8),
                       (uint8_t)(baud >> 16), (uint8_t)(baud >> 24),
                       0x01, 0, 0x01, 0, 0, 0, 0, 0, 0, 0};
  uint8_t a = 0, b = 0;
  for (int i = 2; i < 26; ++i) {
    a = (uint8_t)(a + frame[i]);
    b = (uint8_t)(b + a);
  }
  frame[26] = a;
  frame[27] = b;
  return serial.write(frame, sizeof(frame)) == (int)sizeof(frame);
}

inline bool Parser::feed(uint8_t b) {
  switch (st_) {
    case kStSync1:
      st_ = (b == kSync1) ? kStSync2 : kStSync1;
      return false;
    case kStSync2:
      // B5 B5 -> the second B5 is a fresh sync1 candidate; any other byte
      // resets the search.
      st_ = (b == kSync2) ? kStClass : (b == kSync1 ? kStSync2 : kStSync1);
      return false;
    case kStClass:
      cls_ = b; ckA_ = b; ckB_ = b; st_ = kStId;
      return false;
    case kStId:
      id_ = b; ckA_ = (uint8_t)(ckA_ + b); ckB_ = (uint8_t)(ckB_ + ckA_);
      st_ = kStLenLo;
      return false;
    case kStLenLo:
      lenLo_ = b; ckA_ = (uint8_t)(ckA_ + b); ckB_ = (uint8_t)(ckB_ + ckA_);
      st_ = kStLenHi;
      return false;
    case kStLenHi: {
      lenHi_ = b;
      ckA_ = (uint8_t)(ckA_ + b); ckB_ = (uint8_t)(ckB_ + ckA_);
      uint32_t len = (uint16_t)lenLo_ | ((uint32_t)lenHi_ << 8);
      if (len > kMaxPayload) { st_ = kStSync1; return false; }  // oversize: resync
      payLen_ = (uint8_t)len;
      payIdx_ = 0;
      st_ = payLen_ ? kStPay : kStCkA;
      return false;
    }
    case kStPay:
      pay_[payIdx_++] = b;
      ckA_ = (uint8_t)(ckA_ + b); ckB_ = (uint8_t)(ckB_ + ckA_);
      if (payIdx_ >= payLen_) st_ = kStCkA;
      return false;
    case kStCkA:
      ckExpA_ = b; st_ = kStCkB;
      return false;
    case kStCkB: {
      st_ = kStSync1;
      if (ckA_ != ckExpA_ || ckB_ != b) return false;  // checksum fail
      if (cls_ != kClassNav || id_ != kIdNavPvt || payLen_ != kNavPvtLen)
        return false;
      decodePvt_();
      pvtReady_ = true;
      return true;
    }
  }
  return false;
}

// Decode the 92-byte NAV-PVT payload (offsets per UBX-15031086; little endian).
inline void Parser::decodePvt_() {
  auto u16 = [&](size_t o) {
    return (uint16_t)pay_[o] | ((uint16_t)pay_[o + 1] << 8);
  };
  auto i32 = [&](size_t o) {
    return (int32_t)((uint32_t)pay_[o] | ((uint32_t)pay_[o + 1] << 8) |
                     ((uint32_t)pay_[o + 2] << 16) | ((uint32_t)pay_[o + 3] << 24));
  };
  auto u32 = [&](size_t o) { return (uint32_t)i32(o); };
  pvt_.year   = u16(4);
  pvt_.month  = pay_[6];
  pvt_.day    = pay_[7];
  pvt_.hour   = pay_[8];
  pvt_.minute = pay_[9];
  pvt_.second = pay_[10];
  pvt_.fixType = pay_[20];
  pvt_.flags   = pay_[21];
  pvt_.numSV   = pay_[23];
  pvt_.lon = i32(24);   // 1e-7 deg
  pvt_.lat = i32(28);   // 1e-7 deg
  pvt_.hMSL = i32(36);  // mm
  pvt_.hAcc = u32(40);  // mm
  pvt_.vAcc = u32(44);  // mm
  pvt_.velN = i32(48);  // mm/s NED
  pvt_.velE = i32(52);
  pvt_.velD = i32(56);
  pvt_.sAcc = u32(68);  // mm/s
}

}  // namespace ubx