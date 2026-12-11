#pragma once
#include "Arduino.h"
class SoftwareSerial : public Stream {
public:
  bool overflowFlag = false;
  SoftwareSerial(int, int) {}
  bool overflow() { bool result = overflowFlag; overflowFlag = false; return result; }
};
