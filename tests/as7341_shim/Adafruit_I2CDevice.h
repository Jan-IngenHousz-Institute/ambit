#pragma once
#include "Wire.h"
class Adafruit_I2CDevice {
public:
    Adafruit_I2CDevice(uint8_t, TwoWire *) {}
    bool begin();
};
