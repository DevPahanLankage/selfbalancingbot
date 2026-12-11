#pragma once
#include <stdint.h>
#include <stddef.h>
#include <deque>
#include <cassert>

struct __FlashStringHelper {};
#define F(text) reinterpret_cast<const __FlashStringHelper *>(text)
const uint8_t LOW = 0, HIGH = 1, OUTPUT = 1, LED_BUILTIN = 13;
const float RAD_TO_DEG = 57.29577951308232f;
static uint64_t simulatedTimeUs = 0;
static int pinLevels[32] = {}, pwmValues[32] = {};
inline uint32_t micros() { return static_cast<uint32_t>(simulatedTimeUs); }
inline uint32_t millis() { return static_cast<uint32_t>(simulatedTimeUs / 1000); }
inline void delay(uint32_t ms) { simulatedTimeUs += uint64_t(ms) * 1000; }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, int value) { pinLevels[pin] = value; }
inline void analogWrite(uint8_t pin, int value) {
  assert(value >= 0 && value <= 255);
  pwmValues[pin] = value;
}

class Stream {
public:
  std::deque<uint8_t> rx;
  int txSpace = 64;
  unsigned writes = 0;
  void begin(unsigned long) {}
  int available() { return static_cast<int>(rx.size()); }
  int read() { int value = rx.front(); rx.pop_front(); return value; }
  int availableForWrite() { return txSpace; }
  template<typename T> size_t print(T) { return 0; }
  template<typename T> size_t print(T, int) { return 0; }
  template<typename T> size_t println(T) { return 0; }
  template<typename T> size_t println(T, int) { return 0; }
  size_t println() { return 0; }
  size_t write(const char *, size_t count) { ++writes; return count; }
  void enqueue(const char *text) { while (*text) rx.push_back(*text++); }
};
static Stream Serial;
