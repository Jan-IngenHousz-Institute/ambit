#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

using byte = uint8_t;
constexpr uint8_t LSBFIRST = 0;
uint32_t millis();
void delay(unsigned long ms);
inline void delayMicroseconds(unsigned long) {}

struct SerialStub {
    template <class T> void print(T) {}
    template <class T> void println(T) {}
    void println() {}
    void printf(const char *, ...) {}
    int available() { return 0; }
    int read() { return -1; }
};
extern SerialStub Serial;
struct EspStub {
    uint64_t getEfuseMac() { return 0; }
    uint32_t getSketchSize() { return 0; }
};
extern EspStub ESP;
#define ESP_LOGE(tag, ...) ((void)(tag))
