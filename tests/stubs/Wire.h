#pragma once
#include "Arduino.h"
#include <vector>

class TwoWire {
public:
  bool fail = false, injectTimeout = false, timeoutFlag = false;
  uint8_t deviceAddress = 0x68, address = 0, reg = 0;
  uint8_t registers[128] = {}, sample[14] = {};
  std::vector<uint8_t> tx;
  std::deque<uint8_t> rx;
  TwoWire() { registers[0x75] = 0x68; }
  void begin() {}
  void setClock(uint32_t) {}
  void setWireTimeout(uint32_t, bool) {}
  void clearWireTimeoutFlag() { timeoutFlag = false; }
  bool getWireTimeoutFlag() { return timeoutFlag; }
  void beginTransmission(uint8_t target) { address = target; tx.clear(); }
  size_t write(uint8_t value) { tx.push_back(value); return 1; }
  uint8_t endTransmission(bool = true) {
    if (fail || address != deviceAddress) return 2;
    if (!tx.empty()) reg = tx[0];
    if (tx.size() == 2 && reg < 128) registers[reg] = tx[1];
    return 0;
  }
  uint8_t requestFrom(uint8_t target, uint8_t count) {
    rx.clear();
    if (injectTimeout) { timeoutFlag = true; return 0; }
    if (fail || target != deviceAddress) return 0;
    for (uint8_t i = 0; i < count; ++i) {
      rx.push_back(reg == 0x3B ? sample[i] : registers[(reg + i) % 128]);
    }
    return count;
  }
  int read() { int value = rx.front(); rx.pop_front(); return value; }
};
static TwoWire Wire;
