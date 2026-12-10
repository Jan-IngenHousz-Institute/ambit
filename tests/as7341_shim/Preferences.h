#pragma once

#include <stddef.h>
#include <stdint.h>

class Preferences {
 public:
  bool begin(const char *, bool) { return true; }
  void end() {}
  bool isKey(const char *) { return false; }
  size_t getBytes(const char *, void *, size_t) { return 0; }
  size_t getString(const char *, char *, size_t) { return 0; }
  double getDouble(const char *, double fallback) { return fallback; }
  float getFloat(const char *, float fallback) { return fallback; }
  uint32_t getUInt(const char *, uint32_t fallback) { return fallback; }
  uint16_t getUShort(const char *, uint16_t fallback) { return fallback; }
  uint8_t getUChar(const char *, uint8_t fallback) { return fallback; }
  size_t putDouble(const char *, double) { return 0; }
  size_t putFloat(const char *, float) { return 0; }
  size_t putUInt(const char *, uint32_t) { return 0; }
  size_t putString(const char *, const char *) { return 0; }
};
