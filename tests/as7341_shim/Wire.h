#pragma once
#include "Arduino.h"

// Only the old console's direct-register diagnostics use these Wire methods.
// The spectral tests inject register transactions through the BusIO shim.
struct TwoWire {
    void beginTransmission(uint8_t) {}
    void write(uint8_t) {}
    uint8_t endTransmission() { return 0; }
    uint8_t requestFrom(uint8_t, uint8_t, uint8_t) { return 0; }
    int read() { return -1; }
};
extern TwoWire Wire;
