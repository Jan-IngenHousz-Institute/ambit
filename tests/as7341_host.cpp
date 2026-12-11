// SPDX-License-Identifier: CERN-OHL-S-2.0
#include <cassert>
#include <cstdio>
#include <cstring>

#include "core.h"

using namespace ambit_calibration;
TwoWire Wire;
SerialStub Serial;
EspStub ESP;
void test_spec_exposure_nvs();

namespace {
struct FakeSensor {
    uint8_t reg[256] = {};
    uint32_t now = 0;
    uint32_t io_ms = 1;
    unsigned transfers = 0;
    unsigned fail_transfer = 0;
    unsigned integrations = 0;
    bool low = true;
    bool stuck_smux = false;
    bool fail_high_data = false;
    bool fail_status = false;
    unsigned failed_polls = 0;
    bool saturated[2] = {};
    uint32_t conversion_ms[2] = {};
    uint32_t started_at = 0;
    uint16_t counts[2][6] = {{257, 513, 769, 1025, 1281, 1537},
                             {1793, 2049, 2305, 2561, 2817, 3073}};

    bool transfer() {
        now += io_ms;
        return ++transfers != fail_transfer;
    }
} chip;

void reset_chip() {
    chip = FakeSensor();
    chip.reg[AS7341_WHOAMI] = AS7341_CHIP_ID << 2;
    as7341_setup = false;
}

core_spectrum_t read(const SpecExposure &exposure) {
    core_spectrum_t result;
    core_read_spectrum(&result, SPEC_REQUEST_ONE_SHOT, &exposure);
    return result;
}

void assert_fault(const core_spectrum_t &s) {
    assert(s.flags & SPEC_FLAG_FAULT);
    assert(s.raw.fault && s.raw.sat_mask == 0 && !s.raw.analog_saturated);
    for (auto v : s.raw.raw) assert(v == 0);
}
} // namespace

uint32_t millis() { return chip.now; }
void delay(unsigned long ms) { chip.now += ms; }
bool Adafruit_I2CDevice::begin() { return chip.transfer(); }

bool Adafruit_BusIO_Register::write(uint8_t *bytes, uint8_t length) {
    if (!chip.transfer()) return false;
    if (addr != AS7341_ENABLE) assert(!(chip.reg[AS7341_ENABLE] & 0x02));
    if (addr == 0x00) {
        assert(length == 20 && chip.reg[AS7341_CFG6] == 0x10);
        chip.low = bytes[0] == 0x30;
        const uint8_t low[20] = {0x30,1,0,0,0,0x42,0,0,0x50,0,0,0,0x20,4,0,0x30,1,0x50,0,6};
        const uint8_t high[20] = {0,0,0,0x40,2,0,0x10,3,0x50,0x10,3,0,0,0,0x24,0,0,0x50,0,6};
        assert(memcmp(bytes, chip.low ? low : high, length) == 0);
    }
    if (addr == AS7341_ENABLE && (bytes[0] & 0x02) && !(chip.reg[addr] & 0x02)) {
        assert(bytes[0] & 1); // PON
        ++chip.integrations;
        chip.started_at = chip.now;
    }
    memcpy(chip.reg + addr, bytes, length);
    return true;
}

bool Adafruit_BusIO_Register::read(uint8_t *bytes, uint8_t length) {
    if (!chip.transfer()) return false;
    if (addr == AS7341_ENABLE && !chip.stuck_smux) chip.reg[addr] &= ~0x10;
    const unsigned bank = chip.low ? 0 : 1;
    if (addr == AS7341_STATUS2) {
        assert(length == 1 && (chip.reg[AS7341_ENABLE] & 2));
        if (chip.fail_status) {
            assert(++chip.failed_polls == 1); // a regression fails here instead of hanging CI
            return false;
        }
        bytes[0] = chip.now - chip.started_at >= chip.conversion_ms[bank] ? 0x40 : 0;
        if (chip.saturated[bank]) bytes[0] |= 8;
    } else if (addr == AS7341_ASTATUS_) {
        assert(length == 13 && chip.now - chip.started_at >= chip.conversion_ms[bank]);
        if (bank == 1 && chip.fail_high_data) return false;
        bytes[0] = chip.reg[AS7341_CFG1];
        for (unsigned i = 0; i < 6; ++i) {
            bytes[1 + 2*i] = chip.counts[bank][i] & 0xff;
            bytes[2 + 2*i] = chip.counts[bank][i] >> 8;
        }
    } else {
        assert(addr != AS7341_CH0_DATA_L); // an unlatched burst mixes conversions
        memcpy(bytes, chip.reg + addr, length);
    }
    return true;
}

int main() {
    reset_chip();
    test_spec_exposure_nvs();

    const SpecExposure maximum = {2, 179, 1999};
    const SpecExposure short_exposure = {4, 9, 99}; // 1000 steps
    reset_chip();
    chip.conversion_ms[0] = chip.conversion_ms[1] = 1001;
    chip.counts[0][0] = 65534;
    chip.counts[1][5] = 65535; // NIR in high bank
    chip.saturated[0] = true;
    auto s = read(maximum);
    assert(s.flags == (SPEC_FLAG_SATURATED | SPEC_FLAG_ANALOG_SAT));
    assert(s.raw.sat_mask == (1U << 8));
    assert(s.raw.raw[0] == 65534 && s.raw.raw[8] == 65535 && s.raw.raw[9] == 2817);
    assert(chip.integrations == 2 && chip.now < 3000);
    assert(chip.reg[AS7341_ATIME] == 179 && chip.reg[AS7341_ASTEP_L] == 0xcf &&
           chip.reg[AS7341_ASTEP_H] == 0x07 && chip.reg[AS7341_CFG1] == 2);

    reset_chip();
    assert(spec_exposure_set(short_exposure));
    for (auto &bank : chip.counts) for (auto &count : bank) count = 999;
    chip.counts[0][1] = 1000;
    chip.counts[0][4] = 1000; // the unused low-bank Clear must not set bit 9
    chip.counts[1][4] = 1000;
    chip.saturated[1] = true;
    const uint8_t refused_frame[8] = {35, 2, 0, 0, 0, 0, 0, 0};
    SpecExposure decoded;
    auto request = decode_spec_raw_request(refused_frame, &decoded);
    core_read_spectrum(&s, request, &decoded);
    assert(s.flags == (SPEC_FLAG_SATURATED | SPEC_FLAG_ANALOG_SAT | SPEC_FLAG_ONE_SHOT_REFUSED));
    assert(s.raw.sat_mask == ((1U << 1) | (1U << 9)));
    assert(s.raw.gain_high == 4 && s.raw.atime == 9 && s.raw.astep == 99);
    assert(spec_exposure_set(SPEC_EXPOSURE_DEFAULT));

    // NACK each successive transaction on a healthy two-bank acquisition:
    // begin, chip ID, power, ENABLE/CFG6 read-modify-write, both maps, SMUX
    // polls, exposure writes, integration start, STATUS2 and latched data.
    reset_chip();
    s = read(SPEC_EXPOSURE_DEFAULT);
    assert(s.flags == 0);
    const unsigned transfers = chip.transfers;
    for (unsigned i = 1; i <= transfers; ++i) {
        reset_chip();
        chip.fail_transfer = i;
        assert_fault(read(SPEC_EXPOSURE_DEFAULT));
        assert(chip.transfers == i); // no second bank or spinning after a NACK
        assert(read(SPEC_EXPOSURE_DEFAULT).flags == 0); // recover on next command
    }

    reset_chip();
    chip.reg[AS7341_WHOAMI] = 0xff;
    core_read_spectrum(&s, request, &decoded);
    assert_fault(s);
    assert(s.flags & SPEC_FLAG_ONE_SHOT_REFUSED);
    assert(chip.integrations == 0);

    reset_chip();
    chip.fail_high_data = true;
    uint16_t legacy[10];
    memset(legacy, 0xff, sizeof(legacy));
    assert(get_PAR(legacy) == 0.0 && chip.integrations == 2);
    for (auto count : legacy) assert(count == 0);
    chip.fail_high_data = false;
    assert(spec_exposure_set(short_exposure));
    assert(get_PAR(legacy) > 0.0 && legacy[0] == 257 * Spec_COE1);
    assert(chip.reg[AS7341_CFG1] == SPEC_EXPOSURE_DEFAULT.gain);
    assert(chip.reg[AS7341_ATIME] == SPEC_EXPOSURE_DEFAULT.atime);
    assert((chip.reg[AS7341_ASTEP_L] | (chip.reg[AS7341_ASTEP_H] << 8)) ==
           SPEC_EXPOSURE_DEFAULT.astep);

    // The blocking driver API accepts long integrations. A bus failure must
    // still interrupt that unlimited wait; a high-bank failure returns false.
    reset_chip();
    uint16_t all[12];
    assert(as7341.begin());
    chip.conversion_ms[0] = 3200;
    assert(as7341.readAllChannels(all));
    assert(memcmp(all, chip.counts, sizeof(all)) == 0);
    chip.fail_status = true;
    assert(!as7341.readAllChannels(all));
    assert(chip.failed_polls == 1 && chip.integrations == 3);

    reset_chip();
    assert(as7341.begin());
    unsigned before_read = chip.transfers;
    assert(as7341.readAllChannels(all));
    const unsigned legacy_transfers = chip.transfers - before_read;
    for (unsigned i = 1; i <= legacy_transfers; ++i) {
        reset_chip();
        assert(as7341.begin());
        chip.fail_transfer = chip.transfers + i;
        assert(!as7341.readAllChannels(all));
        assert(chip.transfers == chip.fail_transfer);
    }

    // Low bank is late but valid, high never completes. One deadline starting
    // before initialization also holds across the 32-bit millis() rollover.
    reset_chip();
    chip.now = UINT32_MAX - 1000;
    const uint32_t start = chip.now;
    chip.conversion_ms[0] = 2050;
    chip.conversion_ms[1] = UINT32_MAX;
    assert_fault(read(maximum));
    assert(chip.integrations == 2);
    assert(chip.now - start >= 2999 && chip.now - start <= 3001);

    reset_chip();
    chip.io_ms = 47;
    chip.stuck_smux = true;
    assert_fault(read(maximum));
    assert(chip.integrations == 0 && chip.now < 2000);
    puts("AS7341 acquisition, core flags, cmd 31 and NVS reload passed");
}
