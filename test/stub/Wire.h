// Host stand-in for Wire: the test supplies the register contents.
#pragma once
#include "Arduino.h"
struct TwoWire {
  uint8_t addr = 0, reg = 0; int nw = 0; std::deque<uint8_t> rx;
  void begin(int, int, uint32_t) {}
  void beginTransmission(uint8_t a) { addr = a; nw = 0; }
  void write(uint8_t b) { if (nw++ == 0) reg = b; else onWrite(b); }
  int endTransmission(bool = true) { return 0; }
  int requestFrom(uint8_t a, uint8_t n) { addr = a; rx.clear(); fill(n); return (int)rx.size(); }
  int available() { return (int)rx.size(); }
  int read() { int c = rx.front(); rx.pop_front(); return c; }
  void onWrite(uint8_t v); void fill(uint8_t n);
};
extern TwoWire Wire;
