#pragma once
#include "Adafruit_I2CDevice.h"

// Match BusIO's failure semantics: read() returns UINT32_MAX and a bitfield
// read discards the acknowledgement. Checked buffer reads return false.
class Adafruit_BusIO_Register {
public:
    Adafruit_BusIO_Register(Adafruit_I2CDevice *, uint8_t addr, uint8_t width = 1,
                            uint8_t = LSBFIRST) : addr(addr), width(width) {}
    bool read(uint8_t *bytes, uint8_t length = 1);
    bool write(uint8_t *bytes, uint8_t length);
    bool write(uint32_t value) {
        uint8_t bytes[2] = {(uint8_t)value, (uint8_t)(value >> 8)};
        return write(bytes, width);
    }
    uint32_t read() {
        uint8_t bytes[2] = {};
        return read(bytes, width) ? bytes[0] | ((uint32_t)bytes[1] << 8) : UINT32_MAX;
    }
private:
    uint8_t addr, width;
};

class Adafruit_BusIO_RegisterBits {
public:
    Adafruit_BusIO_RegisterBits(Adafruit_BusIO_Register *reg, uint8_t bits, uint8_t shift)
        : reg(reg), mask((1U << bits) - 1), shift(shift) {}
    uint32_t read() { return (reg->read() >> shift) & mask; }
    bool write(uint32_t value) {
        return reg->write((reg->read() & ~(mask << shift)) | ((value & mask) << shift));
    }
private:
    Adafruit_BusIO_Register *reg;
    uint32_t mask, shift;
};
