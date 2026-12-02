#ifndef _CALIBRATION_MATH_H_
#define _CALIBRATION_MATH_H_

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

namespace ambit_calibration {

enum AdpdChannel : uint8_t {
    S630 = 0,
    R630 = 1,
    SUN = 2,
    LEAF = 3,
    S730 = 4,
    R730 = 5,
    CHANNEL_COUNT = 6,
};

// These limits are part of the calibration contract, not transport-specific
// policy. Keep every text, binary, and NVS-load path on the same predicates so
// a value cannot be accepted over one frontend and rejected after reboot.
constexpr float ACTINIC_COEFFICIENT_MIN = 0.01f;  // exclusive
constexpr float ACTINIC_COEFFICIENT_MAX = 1.0f;   // inclusive
constexpr float SPEC_COEFFICIENT_MIN = 0.05f;     // inclusive
constexpr float SPEC_COEFFICIENT_MAX = 100.0f;    // inclusive
constexpr uint32_t MAX_ADPD_BASELINE = 0xFFFFFFU;
constexpr uint32_t MAX_S630_BASELINE = 400U;

inline bool valid_actinic_coefficient(float value) {
    return isfinite(value) && value > ACTINIC_COEFFICIENT_MIN &&
           value <= ACTINIC_COEFFICIENT_MAX;
}

inline bool valid_spec_coefficient(float value) {
    return isfinite(value) && value >= SPEC_COEFFICIENT_MIN &&
           value <= SPEC_COEFFICIENT_MAX;
}

inline bool valid_adpd_baseline(const uint32_t values[CHANNEL_COUNT]) {
    if (values == nullptr || values[S630] > MAX_S630_BASELINE) return false;
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i) {
        if (values[i] > MAX_ADPD_BASELINE) return false;
    }
    return true;
}

// ── Spectral / PAR calibration (the cmd 35 three-tier chain) ────────────────
// Ten AS7341 channels in the reported wavelength order: F1..F8, NIR, Clear.
constexpr uint8_t SPEC_CHANNEL_COUNT = 10;

// These bounds are provisional. They exist to keep obvious garbage out of NVS
// and off the wire; the real ranges are only knowable once the LR1-B /
// Li-250A campaign produces fitted vectors (plans/AMBIT_COMMAND35_SPECPAR.md
// §11). The element-wise isfinite() check is the load-bearing part today: it is
// the only thing standing between a bad write and a NaN propagating through the
// tier-1 divide into every downstream field of the cmd 35 payload.
constexpr float SPEC_OFFSET_MAX = 1.0f;         // exclusive; basic-count units
constexpr float SPEC_SENS_MAX = 1000.0f;        // inclusive
constexpr float PAR_WEIGHT_ABS_MAX = 1.0e4f;
constexpr float PAR_SLOPE_MAX = 100.0f;         // inclusive
constexpr float PAR_INTERCEPT_ABS_MAX = 500.0f;

inline bool valid_spec_offset(const float values[SPEC_CHANNEL_COUNT]) {
    if (values == nullptr) return false;
    for (uint8_t i = 0; i < SPEC_CHANNEL_COUNT; ++i) {
        if (!isfinite(values[i]) || values[i] < 0.0f ||
            values[i] >= SPEC_OFFSET_MAX) {
            return false;
        }
    }
    return true;
}

inline bool valid_spec_sens(const float values[SPEC_CHANNEL_COUNT]) {
    if (values == nullptr) return false;
    for (uint8_t i = 0; i < SPEC_CHANNEL_COUNT; ++i) {
        if (!isfinite(values[i]) || values[i] <= 0.0f ||
            values[i] > SPEC_SENS_MAX) {
            return false;
        }
    }
    return true;
}

// Signs are deliberately unconstrained: the tier-2 fit legitimately produces a
// negative NIR/Clear term (stray-light subtraction), and constraining the
// visible channels is a fitting decision that belongs in the host tooling, not
// in a firmware acceptance test.
inline bool valid_par_weight(const float values[SPEC_CHANNEL_COUNT]) {
    if (values == nullptr) return false;
    for (uint8_t i = 0; i < SPEC_CHANNEL_COUNT; ++i) {
        if (!isfinite(values[i]) || fabsf(values[i]) > PAR_WEIGHT_ABS_MAX) {
            return false;
        }
    }
    return true;
}

inline bool valid_par_slope(float value) {
    return isfinite(value) && value > 0.0f && value <= PAR_SLOPE_MAX;
}

inline bool valid_par_intercept(float value) {
    return isfinite(value) && fabsf(value) <= PAR_INTERCEPT_ABS_MAX;
}

// par_weight ships all-zero until tier 2 is fitted, which would make the
// computed PAR collapse to par_intercept. The cmd 35 handler reports that
// through flags bit2 rather than passing a meaningless number off as a reading.
inline bool par_weight_is_unset(const float values[SPEC_CHANNEL_COUNT]) {
    if (values == nullptr) return true;
    for (uint8_t i = 0; i < SPEC_CHANNEL_COUNT; ++i) {
        if (values[i] != 0.0f) return false;
    }
    return true;
}

// ── AS7341 exposure: gain, ATIME, ASTEP ─────────────────────────────────────
// Integration time per SMUX bank is (ATIME+1) * (ASTEP+1) ticks of 2.78 us.
//
// Two exposures are in use. SPEC_EXPOSURE_DEFAULT is the one the firmware
// shipped pinned to, and the legacy PAR path (binary cmd 31, text and JSON
// PAR / get_par) always measures there: its integer weights were fitted at that
// exposure, and deployed Ambytes have no way to be told about any other. cmd 35
// and its text/JSON mirrors measure at the configured exposure instead, and
// tier 1 below divides gain and integration time back out, so chan[] and PAR do
// not depend on which exposure took the reading.

// as7341_gain_t ordinal of AS7341_GAIN_512X. Restated rather than included so
// this header stays host-compilable without the vendored Adafruit driver.
constexpr uint8_t SPEC_GAIN_ORDINAL_MAX = 10;

constexpr uint8_t SPEC_DEFAULT_GAIN = 2;       // AS7341_GAIN_2X
constexpr uint8_t SPEC_DEFAULT_ATIME = 99;
constexpr uint16_t SPEC_DEFAULT_ASTEP = 499;   // 139 ms, full scale 50000

constexpr uint32_t SPEC_ATIME_MAX = 255;
constexpr uint32_t SPEC_ASTEP_MAX = 65534;     // the datasheet reserves 65535

// Bounds on (ATIME+1)*(ASTEP+1), the integration time per bank.
//
// Lower, 1000 steps = 2.78 ms: full scale is 1000 counts there, so one count is
// already 0.1 % of range. Going shorter trades resolution for headroom that the
// 0.5x gain provides more cheaply.
//
// Upper, 360000 steps = 1.0 s: a reading is two integrations (one per SMUX bank)
// and every host gives up on the reply after 5 s: the Ambyte
// (device_commands.c), the openJII driver (DEFAULT_TIMEOUT) and the Calibratron
// (AmbitLink.spec_raw). Two seconds of integration leaves room for the bounded
// data-ready waits in spec_meas.cpp.
constexpr uint32_t SPEC_EXPOSURE_STEPS_MIN = 1000;
constexpr uint32_t SPEC_EXPOSURE_STEPS_MAX = 360000;

// The channel data registers are 16 bits wide.
constexpr uint32_t SPEC_COUNT_MAX = 0xFFFF;

/* Integration-time tick, in MILLISECONDS. Three conventions are in circulation
 * (ams AN000633 and the correction workbook use ms; miniPar's firmware uses
 * seconds; cmd 35's original comment prescribed no tick at all). ms is the one
 * every published ams constant is expressed in (the dark offsets and the 721x10
 * reconstruction matrix both), so picking anything else means fixing up every
 * vendor number, in opposite directions for offsets and weights. Sanity anchor:
 * ATIME 99 / ASTEP 499 must give tint = 139 ms. */
constexpr float SPEC_TICK_MS = 2.78e-3f;

struct SpecExposure {
    uint8_t gain;     // as7341_gain_t ordinal, applied to both SMUX banks
    uint8_t atime;
    uint16_t astep;
};

constexpr SpecExposure SPEC_EXPOSURE_DEFAULT = {
    SPEC_DEFAULT_GAIN, SPEC_DEFAULT_ATIME, SPEC_DEFAULT_ASTEP};

inline bool same_spec_exposure(const SpecExposure &a, const SpecExposure &b) {
    return a.gain == b.gain && a.atime == b.atime && a.astep == b.astep;
}

inline uint32_t spec_exposure_steps(uint8_t atime, uint16_t astep) {
    return (static_cast<uint32_t>(atime) + 1U) * (static_cast<uint32_t>(astep) + 1U);
}

// Takes uint32_t so a text or JSON value is range-checked here before anything
// narrows it: 256 must be refused as an ATIME, not wrapped to 0. The ranges are
// tested before the product so the multiplication cannot overflow.
inline bool valid_spec_exposure(uint32_t gain, uint32_t atime, uint32_t astep) {
    if (gain > SPEC_GAIN_ORDINAL_MAX || atime > SPEC_ATIME_MAX ||
        astep > SPEC_ASTEP_MAX) {
        return false;
    }
    const uint32_t steps = spec_exposure_steps(static_cast<uint8_t>(atime),
                                               static_cast<uint16_t>(astep));
    return steps >= SPEC_EXPOSURE_STEPS_MIN && steps <= SPEC_EXPOSURE_STEPS_MAX;
}

inline bool valid_spec_exposure(const SpecExposure &exposure) {
    return valid_spec_exposure(exposure.gain, exposure.atime, exposure.astep);
}

/* The CONFIGURED exposure (set_spec_exp, the NVS key, a mode-0 cmd 35) stops at
 * 8x. Tier 1 divides by the nominal gain, and the lamp run of 2026-12-02
 * (plans/HW_CONFORMANCE.md) measured how far the real steps sit from it against
 * 2x, the gain every calibration was fitted at: 0.5x-4x within 0.3 %, 8x 2.9 %
 * low, then lower at every step (16x 3.2 %, 32x 3.7 %, 128x 4.9 %, 512x ~10 %).
 * From 16x up a stored setting would bias every later chan[] and PAR past the
 * 3 % acceptance limit, with nothing in the reply to say so. Longer integration
 * is exact to 0.1 % and gives up to 7x the default signal on its own.
 *
 * One-shots keep the full 0.5x-512x range: they never persist, the header tells
 * the host which gain took the reading, and they are how a host measures those
 * gain steps in the first place. Raise this bound only together with a per-gain
 * correction in tier 1. */
constexpr uint8_t SPEC_CONFIGURED_GAIN_MAX = 4;   // AS7341_GAIN_8X

inline bool valid_configured_spec_exposure(uint32_t gain, uint32_t atime, uint32_t astep) {
    return gain <= SPEC_CONFIGURED_GAIN_MAX && valid_spec_exposure(gain, atime, astep);
}

inline bool valid_configured_spec_exposure(const SpecExposure &exposure) {
    return valid_configured_spec_exposure(exposure.gain, exposure.atime, exposure.astep);
}

/* ADC full scale for this exposure, capped at the 16-bit register. The cap is
 * load-bearing: past 65535 steps (182 ms; ATIME 99 with ASTEP 655 and up) the
 * uncapped product is a count no channel can reach, so comparing against it
 * would never report saturation. The Calibratron's full_scale_counts() caps the
 * same way, and its verify_firmware_math compares sat_mask against it. */
inline uint32_t spec_full_scale(uint8_t atime, uint16_t astep) {
    const uint32_t steps = spec_exposure_steps(atime, astep);
    return steps > SPEC_COUNT_MAX ? SPEC_COUNT_MAX : steps;
}

// Integration time in ms for the exposure a reading REPORTS, not for a constant.
inline float spec_tint_ms(uint8_t atime, uint16_t astep) {
    return (static_cast<float>(atime) + 1.0f) * (static_cast<float>(astep) + 1.0f) *
           SPEC_TICK_MS;
}

/* as7341_gain_t is an ORDINAL, not a multiplier: n means 0.5 * 2^n, so ordinal
 * 0 is 0.5x and ordinal 10 is 512x. Dividing counts by the enum value directly
 * would divide by ZERO at AS7341_GAIN_0_5X and be silently wrong at every other
 * setting except ordinal 2, which happens to be the default 2x, so the mistake
 * is invisible in every test at the default exposure. The wire carries the
 * ordinal (compact, and the host already derives a multiplier); every divide goes
 * through here rather than through the vendored Adafruit driver, whose own
 * ordinal->multiplier switch is dead code. */
inline float as7341_gain_multiplier(uint8_t gain_ordinal) {
    if (gain_ordinal > SPEC_GAIN_ORDINAL_MAX) gain_ordinal = SPEC_GAIN_ORDINAL_MAX;
    return 0.5f * static_cast<float>(1UL << gain_ordinal);
}

// NVS blob for the stored exposure. Byte-explicit so it does not depend on
// struct padding: gain, ATIME, ASTEP low byte, ASTEP high byte.
constexpr size_t SPEC_EXPOSURE_BLOB_BYTES = 4;

inline void encode_spec_exposure(const SpecExposure &exposure,
                                 uint8_t out[SPEC_EXPOSURE_BLOB_BYTES]) {
    out[0] = exposure.gain;
    out[1] = exposure.atime;
    out[2] = static_cast<uint8_t>(exposure.astep & 0xFFU);
    out[3] = static_cast<uint8_t>(exposure.astep >> 8);
}

inline SpecExposure decode_spec_exposure(const uint8_t in[SPEC_EXPOSURE_BLOB_BYTES]) {
    SpecExposure exposure;
    exposure.gain = in[0];
    exposure.atime = in[1];
    exposure.astep = static_cast<uint16_t>(in[2] | (in[3] << 8));
    return exposure;
}

/* cmd 35 request bytes 1-7: an optional exposure for one reading.
 *
 *     cmd[1]     mode: 0 = configured exposure, 1 = one-shot
 *     cmd[2]     gain ordinal
 *     cmd[3]     ATIME
 *     cmd[4..5]  ASTEP, little-endian
 *     cmd[6..7]  reserved, must be 0
 *
 * Mode 0 ignores the rest, and it is what every shipped host already sends: the
 * Ambyte builds {35,0,0,0,0,0,0,0} and the Calibratron zero-pads its frames. A
 * one-shot never reaches NVS or the configured exposure, which is what lets the
 * Calibratron compare two exposures A-B-A without writing flash.
 *
 * Anything else is REFUSED rather than guessed at: an unknown mode, an exposure
 * outside the shared bounds, or non-zero reserved bytes (so a future host using
 * them gets a visible refusal from this image, not a silent misreading). The
 * caller then measures at the configured exposure and sets flags bit 4. */
constexpr uint8_t SPEC_REQUEST_MODE_CONFIGURED = 0;
constexpr uint8_t SPEC_REQUEST_MODE_ONE_SHOT = 1;
constexpr size_t SPEC_REQUEST_BYTES = 8;   // the opcode plus the seven above

enum SpecRequestKind : uint8_t {
    SPEC_REQUEST_CONFIGURED = 0,
    SPEC_REQUEST_ONE_SHOT = 1,
    SPEC_REQUEST_REFUSED = 2,
};

inline SpecRequestKind decode_spec_raw_request(const uint8_t cmd[SPEC_REQUEST_BYTES],
                                               SpecExposure *one_shot) {
    if (cmd == nullptr || one_shot == nullptr) return SPEC_REQUEST_REFUSED;
    if (cmd[1] == SPEC_REQUEST_MODE_CONFIGURED) return SPEC_REQUEST_CONFIGURED;
    if (cmd[1] != SPEC_REQUEST_MODE_ONE_SHOT || cmd[6] != 0 || cmd[7] != 0) {
        return SPEC_REQUEST_REFUSED;
    }

    SpecExposure requested;
    requested.gain = cmd[2];
    requested.atime = cmd[3];
    requested.astep = static_cast<uint16_t>(cmd[4] | (cmd[5] << 8));
    if (!valid_spec_exposure(requested)) return SPEC_REQUEST_REFUSED;

    *one_shot = requested;
    return SPEC_REQUEST_ONE_SHOT;
}

// The three-tier chain cmd 35 reports (plans/AMBIT_COMMAND35_SPECPAR.md §5).
struct SpecTierResult {
    float chan[SPEC_CHANNEL_COUNT];   // goal A: offset-corrected, spectrally scaled
    float par_tier2;                  // goal B tier 2, before slope/intercept
    float par;                        // goal B tier 3
    uint16_t clip_mask;               // bit i = channel i clipped at its dark offset
};

/* Tier 1 normalises raw counts by the exposure the reading reports, which is
 * what keeps every later tier independent of gain and integration time. The
 * float operations and their order are the ones the cmd 35 handler shipped with,
 * so moving the loop here changed no bit of its output; the host test keeps a
 * copy of the original loop to hold that.
 *
 * Slots 0-3 (F1-F4) come from the low SMUX read and divide by gain_low; 4-9
 * (F5-F8, NIR, Clear) come from the high read and divide by gain_high, whatever
 * the SMUX setup functions are named. Neither divisor can be zero: the gain
 * multiplier bottoms out at 0.5x and tint at one tick.
 *
 * PAR comes from s, never from chan[]: folding spec_sens into PAR would mean a
 * future goal-A recalibration silently shifts PAR on every deployed device with
 * no PAR measurement having changed. */
inline void spec_tier_chain(const uint16_t raw[SPEC_CHANNEL_COUNT],
                            uint8_t gain_low, uint8_t gain_high,
                            uint8_t atime, uint16_t astep,
                            const float spec_offset[SPEC_CHANNEL_COUNT],
                            const float spec_sens[SPEC_CHANNEL_COUNT],
                            const float par_weight[SPEC_CHANNEL_COUNT],
                            float par_slope, float par_intercept,
                            SpecTierResult *out) {
    const float tint_ms = spec_tint_ms(atime, astep);
    const float gain_lo = as7341_gain_multiplier(gain_low);
    const float gain_hi = as7341_gain_multiplier(gain_high);

    out->par_tier2 = 0.0f;
    out->clip_mask = 0;
    for (uint8_t i = 0; i < SPEC_CHANNEL_COUNT; ++i) {
        const float gain = (i < 4) ? gain_lo : gain_hi;
        const float x = static_cast<float>(raw[i]) / (gain * tint_ms);   // tier 1

        float s = x - spec_offset[i];
        if (s < 0.0f) {
            // The offset clip is the only nonlinearity in the chain, so report
            // where it bit rather than letting a floor pass for a reading.
            s = 0.0f;
            out->clip_mask |= static_cast<uint16_t>(1U << i);
        }

        out->chan[i] = s * spec_sens[i];          // goal A
        out->par_tier2 += par_weight[i] * s;      // goal B tier 2
    }
    out->par = par_slope * out->par_tier2 + par_intercept;   // goal B tier 3
}

// Text calibration input must distinguish a real zero from atoi-style parse
// failures. strtod lets us reject missing, non-numeric, non-finite, fractional,
// and out-of-range values while accepting harmless surrounding whitespace.
inline bool parse_unsigned_value(const char *text, uint32_t max_value,
                                 uint32_t *value) {
    if (text == nullptr || value == nullptr) return false;

    errno = 0;
    char *end = nullptr;
    const double parsed = strtod(text, &end);
    if (end == text || errno == ERANGE || !isfinite(parsed) || parsed < 0.0 ||
        parsed > static_cast<double>(max_value) ||
        floor(parsed) != parsed) {
        return false;
    }
    while (*end != '\0' && isspace(static_cast<unsigned char>(*end))) ++end;
    if (*end != '\0') return false;

    *value = static_cast<uint32_t>(parsed);
    return true;
}

inline bool parse_adpd_baseline_value(const char *text, uint32_t *value) {
    return parse_unsigned_value(text, MAX_ADPD_BASELINE, value);
}

// Strict float tokeniser for the text calibration vectors. The established
// loose idiom (Serial_Input_Double -> range predicate) is fine where zero is
// already out of range, but par_weight accepts 0.0 as both its default and a
// legitimate fitted value, so a strtod garbage-to-0.0 would be indistinguishable
// from a deliberate write. Same shape as parse_adpd_baseline_value() minus the
// integer clause.
inline bool parse_calibration_float(const char *text, float *value) {
    if (text == nullptr || value == nullptr) return false;

    errno = 0;
    char *end = nullptr;
    const double parsed = strtod(text, &end);
    if (end == text || errno == ERANGE || !isfinite(parsed)) return false;
    while (*end != '\0' && isspace(static_cast<unsigned char>(*end))) ++end;
    if (*end != '\0') return false;

    *value = static_cast<float>(parsed);
    return true;
}

// Unsigned subtraction is defined modulo 2^32, so this remains correct when
// millis() wraps. Timeout must stay below half the uint32_t range, as ours does.
inline bool wrap_safe_timeout_elapsed(uint32_t start, uint32_t now,
                                      uint32_t timeout_ms) {
    return static_cast<uint32_t>(now - start) >= timeout_ms;
}

// Older AMBITs did not store sun/leaf baselines. Keep their established 65000
// correction until a full six-channel calibration has been saved.
inline uint32_t effective_adpd_offset(uint8_t channel,
                                      const uint32_t offsets[CHANNEL_COUNT],
                                      bool has_explicit_offset = false) {
    if (channel >= CHANNEL_COUNT) return 0;
    if (has_explicit_offset || offsets[channel] != 0) return offsets[channel];
    return (channel == SUN || channel == LEAF) ? 65000U : 0U;
}

inline uint32_t apply_adpd_offset(uint8_t channel, uint32_t sample,
                                  const uint32_t offsets[CHANNEL_COUNT],
                                  bool has_explicit_offset = false) {
    const uint32_t offset = effective_adpd_offset(channel, offsets, has_explicit_offset);
    return sample > offset ? sample - offset : 0U;
}

}  // namespace ambit_calibration

#endif  // _CALIBRATION_MATH_H_
