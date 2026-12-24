// Host stand-in for the Arduino core: simulated clock and serial ports.
#pragma once
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <deque>
#include <vector>
#define F(x) x
#define SERIAL_8N1 0
extern uint64_t simUs;                 // simulated time
inline uint32_t micros() { return (uint32_t)simUs; }
inline uint32_t millis() { return (uint32_t)(simUs / 1000); }
inline void delay(uint32_t ms) { simUs += 1000ull * ms; }
struct Stream {
  std::deque<uint8_t> rx; std::vector<uint8_t> tx; uint32_t baud = 0; bool echo = false;
  void begin(uint32_t b, int = 0, int = 0, int = 0) { baud = b; }
  void updateBaudRate(uint32_t b) { baud = b; }
  void setTxBufferSize(size_t) {} void setRxBufferSize(size_t) {}
  void flush() { onFlush(); }
  virtual void onFlush() {}
  virtual size_t write(const uint8_t* b, size_t n) { tx.insert(tx.end(), b, b + n); return n; }
  int available() { return (int)rx.size(); }
  int read() { int c = rx.front(); rx.pop_front(); return c; }
  void println(const char* s = "") { if (echo) puts(s); }
  void printf(const char* f, ...) { if (!echo) return; va_list a; va_start(a, f); vprintf(f, a); va_end(a); }
};
struct GpsPort : Stream { uint32_t rcvrBaud = 9600; bool pvtOn = false;
  size_t write(const uint8_t* b, size_t n) override; };
extern Stream Serial; extern GpsPort Serial1;
