#pragma once
#include <cstddef>
// No stored values: drivers fall back to their defaults.
struct Preferences {
  bool begin(const char*, bool = false) { return false; }
  size_t getBytes(const char*, void*, size_t) { return 0; }
  size_t putBytes(const char*, const void*, size_t) { return 0; }
  void end() {}
};
