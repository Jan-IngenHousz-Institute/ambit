// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 Jan IngenHousz Institute

#include <stdint.h>

#include <iostream>
#include <limits>
#include <string>

#include "../../src/calibration_math.h"

namespace {

int failures = 0;

void check(bool condition, const std::string &message) {
  if (!condition) {
    ++failures;
    std::cerr << "FAIL: " << message << '\n';
  }
}

void test_legacy_defaults() {
  const uint32_t offsets[ambit_calibration::CHANNEL_COUNT] = {0, 0, 0, 0, 0, 0};
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::S630, 123, offsets) == 123,
        "legacy fluorescence signal stays unchanged");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::R630, 456, offsets) == 456,
        "legacy fluorescence reference stays unchanged");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::SUN, 65123, offsets) == 123,
        "legacy sun correction remains 65000");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::LEAF, 64999, offsets) == 0,
        "legacy leaf correction saturates at zero");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::S730, 789, offsets) == 789,
        "legacy 730 signal stays unchanged");
}

void test_explicit_zero_offsets_are_not_legacy_defaults() {
  const uint32_t offsets[ambit_calibration::CHANNEL_COUNT] = {0, 0, 0, 0, 0, 0};
  check(ambit_calibration::apply_adpd_offset(
            ambit_calibration::SUN, 123, offsets, true) == 123,
        "an explicitly stored zero sun baseline must be honored");
  check(ambit_calibration::apply_adpd_offset(
            ambit_calibration::LEAF, 456, offsets, true) == 456,
        "an explicitly stored zero leaf baseline must be honored");
}

void test_saved_six_channel_baseline() {
  const uint32_t offsets[ambit_calibration::CHANNEL_COUNT] = {10, 20, 30, 40, 50, 60};
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::S630, 110, offsets) == 100,
        "saved s_630 baseline is applied");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::R630, 120, offsets) == 100,
        "saved r_630 baseline is applied");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::SUN, 130, offsets) == 100,
        "saved sun baseline replaces the legacy constant");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::LEAF, 140, offsets) == 100,
        "saved leaf baseline replaces the legacy constant");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::S730, 150, offsets) == 100,
        "saved s_730 baseline is applied");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::R730, 160, offsets) == 100,
        "saved r_730 baseline is applied");
}

void test_saturation_and_invalid_channel() {
  const uint32_t offsets[ambit_calibration::CHANNEL_COUNT] = {100, 100, 100, 100, 100, 100};
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::S630, 99, offsets) == 0,
        "under-baseline values saturate at zero");
  check(ambit_calibration::apply_adpd_offset(ambit_calibration::R730, 100, offsets) == 0,
        "baseline equality returns zero");
  check(ambit_calibration::apply_adpd_offset(99, 123, offsets) == 123,
        "unknown channels are not modified");
}

void test_coefficient_bounds() {
  check(!ambit_calibration::valid_actinic_coefficient(0.01f),
        "actinic lower bound is exclusive");
  check(ambit_calibration::valid_actinic_coefficient(0.0101f),
        "actinic value above the lower bound is accepted");
  check(ambit_calibration::valid_actinic_coefficient(1.0f),
        "actinic upper bound is inclusive");
  check(!ambit_calibration::valid_actinic_coefficient(1.0001f),
        "actinic value above the upper bound is rejected");
  check(ambit_calibration::valid_spec_coefficient(0.05f),
        "spectral lower bound is inclusive");
  check(ambit_calibration::valid_spec_coefficient(100.0f),
        "spectral upper bound is inclusive");
  check(!ambit_calibration::valid_spec_coefficient(0.049f),
        "spectral value below the lower bound is rejected");
  check(!ambit_calibration::valid_spec_coefficient(100.01f),
        "spectral value above the upper bound is rejected");
  check(!ambit_calibration::valid_actinic_coefficient(
            std::numeric_limits<float>::quiet_NaN()) &&
            !ambit_calibration::valid_spec_coefficient(
                std::numeric_limits<float>::infinity()),
        "non-finite coefficients are rejected");
}

void test_strict_baseline_parsing() {
  uint32_t value = 777;
  check(ambit_calibration::parse_adpd_baseline_value("0", &value) && value == 0,
        "an explicit zero baseline parses successfully");
  check(ambit_calibration::parse_adpd_baseline_value(" 16777215 ", &value) &&
            value == ambit_calibration::MAX_ADPD_BASELINE,
        "the maximum baseline and surrounding whitespace are accepted");

  const char *invalid[] = {
      "", " ", "not-a-number", "nan", "inf", "-1", "1.5",
      "16777216", "12tail",
  };
  for (const char *text : invalid) {
    value = 777;
    check(!ambit_calibration::parse_adpd_baseline_value(text, &value),
          std::string("invalid baseline token is rejected: '") + text + "'");
    check(value == 777, "a rejected token does not mutate its output");
  }
  check(!ambit_calibration::parse_adpd_baseline_value(nullptr, &value),
        "a missing baseline token is rejected");
  check(!ambit_calibration::parse_adpd_baseline_value("1", nullptr),
        "a missing baseline output is rejected");
}

void test_baseline_vector_validation() {
  uint32_t values[ambit_calibration::CHANNEL_COUNT] = {
      ambit_calibration::MAX_S630_BASELINE, 1, 2, 3, 4,
      ambit_calibration::MAX_ADPD_BASELINE,
  };
  check(ambit_calibration::valid_adpd_baseline(values),
        "baseline vector accepts both inclusive boundaries");
  values[ambit_calibration::S630] = ambit_calibration::MAX_S630_BASELINE + 1U;
  check(!ambit_calibration::valid_adpd_baseline(values),
        "baseline vector rejects fluorescence baseline above 400");
  values[ambit_calibration::S630] = 0;
  values[ambit_calibration::R730] = ambit_calibration::MAX_ADPD_BASELINE + 1U;
  check(!ambit_calibration::valid_adpd_baseline(values),
        "baseline vector rejects any channel above 24 bits");
  check(!ambit_calibration::valid_adpd_baseline(nullptr),
        "missing baseline vector is rejected");
}

void test_spec_vector_bounds() {
  float offsets[ambit_calibration::SPEC_CHANNEL_COUNT] = {
      0.0f, 0.001f, 0.002f, 0.003f, 0.004f,
      0.005f, 0.006f, 0.007f, 0.008f, 0.009f,
  };
  check(ambit_calibration::valid_spec_offset(offsets),
        "a plausible dark-offset vector is accepted");
  offsets[0] = -0.0001f;
  check(!ambit_calibration::valid_spec_offset(offsets),
        "a negative dark offset is rejected");
  offsets[0] = ambit_calibration::SPEC_OFFSET_MAX;
  check(!ambit_calibration::valid_spec_offset(offsets),
        "the dark-offset upper bound is exclusive");

  float sens[ambit_calibration::SPEC_CHANNEL_COUNT] = {
      1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
  };
  check(ambit_calibration::valid_spec_sens(sens),
        "the shipped unity sensitivity vector is accepted");
  sens[9] = ambit_calibration::SPEC_SENS_MAX;
  check(ambit_calibration::valid_spec_sens(sens),
        "the sensitivity upper bound is inclusive");
  sens[9] = 0.0f;
  check(!ambit_calibration::valid_spec_sens(sens),
        "a zero sensitivity is rejected — it would erase a channel");

  // The tier-2 fit legitimately produces negative NIR/Clear terms, so signs
  // must survive validation while magnitudes and non-finites do not.
  float weights[ambit_calibration::SPEC_CHANNEL_COUNT] = {
      1.0f, 0.9f, 0.8f, 0.7f, 0.6f, 0.5f, 0.4f, 0.3f, -0.2f, -0.1f,
  };
  check(ambit_calibration::valid_par_weight(weights),
        "a tier-2 weight vector with negative stray-light terms is accepted");
  weights[0] = std::numeric_limits<float>::quiet_NaN();
  check(!ambit_calibration::valid_par_weight(weights),
        "a NaN weight is rejected before it can reach the PAR sum");
  weights[0] = -(ambit_calibration::PAR_WEIGHT_ABS_MAX * 1.1f);
  check(!ambit_calibration::valid_par_weight(weights),
        "weight magnitude is bounded in both directions");

  check(!ambit_calibration::valid_spec_offset(nullptr) &&
            !ambit_calibration::valid_spec_sens(nullptr) &&
            !ambit_calibration::valid_par_weight(nullptr),
        "missing spectral vectors are rejected");
}

void test_par_scalar_bounds() {
  check(ambit_calibration::valid_par_slope(1.0f),
        "the shipped unity slope is accepted");
  check(!ambit_calibration::valid_par_slope(0.0f),
        "a zero slope is rejected — it would zero every reading");
  check(!ambit_calibration::valid_par_slope(-1.0f),
        "a negative slope is rejected");
  check(ambit_calibration::valid_par_slope(ambit_calibration::PAR_SLOPE_MAX),
        "the slope upper bound is inclusive");
  check(!ambit_calibration::valid_par_slope(
            std::numeric_limits<float>::infinity()),
        "a non-finite slope is rejected");

  check(ambit_calibration::valid_par_intercept(0.0f),
        "a zero intercept is accepted");
  check(ambit_calibration::valid_par_intercept(
            -ambit_calibration::PAR_INTERCEPT_ABS_MAX),
        "the intercept bound is symmetric and inclusive");
  check(!ambit_calibration::valid_par_intercept(
            ambit_calibration::PAR_INTERCEPT_ABS_MAX * 1.1f),
        "an out-of-range intercept is rejected");
  check(!ambit_calibration::valid_par_intercept(
            std::numeric_limits<float>::quiet_NaN()),
        "a non-finite intercept is rejected");
}

void test_par_weight_unset_detection() {
  float weights[ambit_calibration::SPEC_CHANNEL_COUNT] = {0.0f};
  check(ambit_calibration::par_weight_is_unset(weights),
        "the shipped all-zero weight vector reads as uncalibrated");
  check(ambit_calibration::par_weight_is_unset(nullptr),
        "a missing weight vector reads as uncalibrated");
  // Any single fitted element is enough: cmd 35 flags bit2 must clear as soon
  // as the vector stops collapsing PAR to par_intercept.
  weights[ambit_calibration::SPEC_CHANNEL_COUNT - 1] = -0.001f;
  check(!ambit_calibration::par_weight_is_unset(weights),
        "one non-zero element clears the uncalibrated flag");
}

void test_strict_calibration_float_parsing() {
  float value = -1.0f;
  check(ambit_calibration::parse_calibration_float("0", &value) && value == 0.0f,
        "a deliberate zero parses — par_weight needs this distinguishable");
  check(ambit_calibration::parse_calibration_float(" -0.0075 ", &value) &&
            value < 0.0f,
        "a negative fractional value and surrounding whitespace are accepted");
  check(ambit_calibration::parse_calibration_float("1.5", &value) && value == 1.5f,
        "fractional values are accepted, unlike the baseline parser");

  const char *invalid[] = {"", " ", "not-a-number", "nan", "inf", "1.0tail"};
  for (const char *text : invalid) {
    value = 777.0f;
    check(!ambit_calibration::parse_calibration_float(text, &value),
          std::string("invalid calibration token is rejected: '") + text + "'");
    check(value == 777.0f, "a rejected token does not mutate its output");
  }
  check(!ambit_calibration::parse_calibration_float(nullptr, &value),
        "a missing calibration token is rejected");
  check(!ambit_calibration::parse_calibration_float("1", nullptr),
        "a missing calibration output is rejected");
}

void test_wrap_safe_timeout() {
  check(!ambit_calibration::wrap_safe_timeout_elapsed(100U, 149U, 50U),
        "timeout remains pending one millisecond before its boundary");
  check(ambit_calibration::wrap_safe_timeout_elapsed(100U, 150U, 50U),
        "timeout expires at its boundary");
  check(!ambit_calibration::wrap_safe_timeout_elapsed(
            0xFFFFFFF0U, 0x0000000FU, 32U),
        "timeout remains pending across millis wrap");
  check(ambit_calibration::wrap_safe_timeout_elapsed(
            0xFFFFFFF0U, 0x00000010U, 32U),
        "timeout expires correctly across millis wrap");
}

// ── AS7341 exposure ──────────────────────────────────────────────────────────

// The firmware's spectral seeds (src/nvs1.h), restated because nvs1.h needs
// Arduino.h. Channel order F1..F8, NIR, Clear.
const float kSpecOffset[ambit_calibration::SPEC_CHANNEL_COUNT] = {
    0.00196979f, 0.00724927f, 0.00319381f, 0.001314659f, 0.001468153f,
    0.001858105f, 0.001762778f, 0.00521704f, 0.001f, 0.003f,
};
const float kSpecSens[ambit_calibration::SPEC_CHANNEL_COUNT] = {
    34.950663f, 65.289484f, 72.697997f, 63.273264f, 56.737110f,
    52.958660f, 48.706781f, 42.671670f, 5.781618f, 31.565986f,
};
const float kParWeight[ambit_calibration::SPEC_CHANNEL_COUNT] = {
    40.8063026f, 42.1780116f, 69.8493647f, 85.8748691f, 61.8955888f,
    43.742399f, 51.5713801f, 14.7054614f, -27.2526003f, 19.3083196f,
};

bool same_exposure(const ambit_calibration::SpecExposure &a,
                   const ambit_calibration::SpecExposure &b) {
  return ambit_calibration::same_spec_exposure(a, b);
}

void test_spec_exposure_bounds() {
  check(ambit_calibration::valid_spec_exposure(ambit_calibration::SPEC_EXPOSURE_DEFAULT),
        "the default exposure is accepted");
  check(ambit_calibration::valid_spec_exposure(10, 99, 499), "512x is the top gain");
  check(!ambit_calibration::valid_spec_exposure(11, 99, 499),
        "gain ordinal 11 is rejected");
  check(ambit_calibration::valid_spec_exposure(2, 0, 999),
        "1000 steps (2.78 ms) is the shortest accepted exposure");
  check(!ambit_calibration::valid_spec_exposure(2, 0, 998),
        "999 steps is rejected");
  check(ambit_calibration::valid_spec_exposure(2, 99, 3599),
        "360000 steps (1.0 s) is the longest accepted exposure");
  check(!ambit_calibration::valid_spec_exposure(2, 99, 3600),
        "360100 steps is rejected");
  check(ambit_calibration::valid_spec_exposure(2, 0, 65534),
        "ASTEP 65534 is accepted");
  check(!ambit_calibration::valid_spec_exposure(2, 0, 65535),
        "the reserved ASTEP 65535 is rejected");
  check(ambit_calibration::valid_spec_exposure(2, 255, 999),
        "ATIME 255 is accepted");
  check(!ambit_calibration::valid_spec_exposure(2, 256, 999),
        "ATIME 256 is rejected rather than wrapped to 0");
  check(!ambit_calibration::valid_spec_exposure(0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU),
        "huge values are rejected before the step product can overflow");
}

void test_configured_spec_exposure_bounds() {
  check(ambit_calibration::SPEC_CONFIGURED_GAIN_MAX == 4,
        "the configured gain stops at ordinal 4 (8x), the last step within 3 % of 2x");
  check(ambit_calibration::valid_configured_spec_exposure(ambit_calibration::SPEC_EXPOSURE_DEFAULT),
        "the default exposure is a valid configured exposure");
  for (uint32_t gain = 0; gain <= 4; ++gain) {
    check(ambit_calibration::valid_configured_spec_exposure(gain, 99, 499),
          "configured gain ordinal " + std::to_string(gain) + " is accepted");
  }
  for (uint32_t gain = 5; gain <= 11; ++gain) {
    check(!ambit_calibration::valid_configured_spec_exposure(gain, 99, 499),
          "configured gain ordinal " + std::to_string(gain) + " is refused");
  }
  check(ambit_calibration::valid_spec_exposure(10, 99, 499) &&
            !ambit_calibration::valid_configured_spec_exposure(10, 99, 499),
        "512x stays valid for a one-shot but not for the configured exposure");
  check(ambit_calibration::valid_configured_spec_exposure(4, 99, 3599),
        "8x at the longest integration is accepted");
  check(!ambit_calibration::valid_configured_spec_exposure(4, 99, 3600) &&
            !ambit_calibration::valid_configured_spec_exposure(4, 0, 998) &&
            !ambit_calibration::valid_configured_spec_exposure(4, 256, 999) &&
            !ambit_calibration::valid_configured_spec_exposure(4, 0, 65535),
        "the configured predicate keeps every integration and register bound");
  check(!ambit_calibration::valid_configured_spec_exposure(0xFFFFFFFFU, 99, 499),
        "a huge gain is refused, not narrowed into range");

  // What the NVS loader sees after an upgrade from a pre-release image that
  // allowed 512x: the blob decodes, and the configured predicate refuses it.
  uint8_t blob[ambit_calibration::SPEC_EXPOSURE_BLOB_BYTES] = {0};
  const ambit_calibration::SpecExposure stored_32x = {6, 99, 499};
  ambit_calibration::encode_spec_exposure(stored_32x, blob);
  const ambit_calibration::SpecExposure loaded = ambit_calibration::decode_spec_exposure(blob);
  check(same_exposure(loaded, stored_32x) &&
            !ambit_calibration::valid_configured_spec_exposure(loaded),
        "a stored 32x blob decodes but is refused as a configured exposure");
}

void test_spec_full_scale_and_tint() {
  check(ambit_calibration::spec_full_scale(99, 499) == 50000U,
        "default full scale is 50000");
  check(ambit_calibration::spec_full_scale(0, 65533) == 65534U,
        "full scale below the register limit is the step count");
  check(ambit_calibration::spec_full_scale(0, 65534) == 65535U,
        "65535 steps is exactly the register limit");
  check(ambit_calibration::spec_full_scale(1, 32767) == 65535U,
        "65536 steps caps at 65535, the largest count a channel can return");
  check(ambit_calibration::spec_full_scale(99, 3599) == 65535U,
        "the longest accepted exposure caps at 65535");
  check(ambit_calibration::spec_full_scale(255, 65534) == 65535U,
        "the largest register values cap without overflow");

  check(fabs(ambit_calibration::spec_tint_ms(99, 499) - 139.0f) < 1e-3f,
        "ATIME 99 / ASTEP 499 is 139 ms (the ms-tick sanity anchor)");
  check(fabs(ambit_calibration::spec_tint_ms(0, 999) - 2.78f) < 1e-4f,
        "1000 steps is 2.78 ms");
}

void test_spec_gain_multiplier() {
  for (uint8_t ordinal = 0; ordinal <= ambit_calibration::SPEC_GAIN_ORDINAL_MAX; ++ordinal) {
    const float expected = 0.5f * static_cast<float>(1UL << ordinal);
    check(ambit_calibration::as7341_gain_multiplier(ordinal) == expected,
          "gain ordinal " + std::to_string(ordinal) + " is 0.5 * 2^n");
  }
  check(ambit_calibration::as7341_gain_multiplier(11) == 512.0f &&
            ambit_calibration::as7341_gain_multiplier(255) == 512.0f,
        "ordinals above 10 clamp to 512x");
}

void test_spec_exposure_blob() {
  uint8_t blob[ambit_calibration::SPEC_EXPOSURE_BLOB_BYTES] = {0};
  ambit_calibration::encode_spec_exposure(ambit_calibration::SPEC_EXPOSURE_DEFAULT, blob);
  check(blob[0] == 2 && blob[1] == 99 && blob[2] == 0xF3 && blob[3] == 0x01,
        "the stored layout is gain, ATIME, ASTEP little-endian");

  const ambit_calibration::SpecExposure top = {10, 255, 65534};
  ambit_calibration::encode_spec_exposure(top, blob);
  check(same_exposure(ambit_calibration::decode_spec_exposure(blob), top),
        "the NVS blob round-trips at the top of every range");
}

void test_spec_raw_request() {
  using ambit_calibration::SpecExposure;
  const SpecExposure untouched = {7, 7, 7};
  SpecExposure got = untouched;

  const uint8_t zero[8] = {35, 0, 0, 0, 0, 0, 0, 0};
  check(ambit_calibration::decode_spec_raw_request(zero, &got) ==
                ambit_calibration::SPEC_REQUEST_CONFIGURED &&
            same_exposure(got, untouched),
        "the all-zero frame every shipped host sends means the configured exposure");

  const uint8_t mode0_junk[8] = {35, 0, 6, 99, 0xF3, 0x01, 7, 7};
  check(ambit_calibration::decode_spec_raw_request(mode0_junk, &got) ==
            ambit_calibration::SPEC_REQUEST_CONFIGURED,
        "mode 0 ignores bytes 2-7");

  const uint8_t one_shot[8] = {35, 1, 6, 99, 0xF3, 0x01, 0, 0};
  const SpecExposure expected = {6, 99, 499};
  check(ambit_calibration::decode_spec_raw_request(one_shot, &got) ==
                ambit_calibration::SPEC_REQUEST_ONE_SHOT &&
            same_exposure(got, expected),
        "mode 1 decodes gain, ATIME and little-endian ASTEP");

  const uint8_t top_gain[8] = {35, 1, 10, 99, 0xF3, 0x01, 0, 0};
  const SpecExposure expected_top = {10, 99, 499};
  check(ambit_calibration::decode_spec_raw_request(top_gain, &got) ==
                ambit_calibration::SPEC_REQUEST_ONE_SHOT &&
            same_exposure(got, expected_top),
        "a one-shot may use 512x, above the configured 8x bound");

  const uint8_t shortest[8] = {35, 1, 2, 0, 0xE7, 0x03, 0, 0};   // ASTEP 999
  check(ambit_calibration::decode_spec_raw_request(shortest, &got) ==
            ambit_calibration::SPEC_REQUEST_ONE_SHOT,
        "a one-shot at the shortest accepted exposure is accepted");

  const uint8_t refused[][8] = {
      {35, 1, 11, 99, 0xF3, 0x01, 0, 0},   // gain ordinal 11
      {35, 1, 2, 0, 0xFF, 0xFF, 0, 0},     // reserved ASTEP 65535
      {35, 1, 2, 0, 0xE6, 0x03, 0, 0},     // 999 steps, below the minimum
      {35, 1, 2, 99, 0x10, 0x0E, 0, 0},    // ASTEP 3600: 360100 steps, above the maximum
      {35, 2, 6, 99, 0xF3, 0x01, 0, 0},    // unknown mode
      {35, 1, 6, 99, 0xF3, 0x01, 1, 0},    // reserved byte 6 set
      {35, 1, 6, 99, 0xF3, 0x01, 0, 1},    // reserved byte 7 set
  };
  for (const auto &frame : refused) {
    got = untouched;
    check(ambit_calibration::decode_spec_raw_request(frame, &got) ==
                  ambit_calibration::SPEC_REQUEST_REFUSED &&
              same_exposure(got, untouched),
          "an invalid one-shot is refused and leaves the output alone (mode " +
              std::to_string(frame[1]) + ", gain " + std::to_string(frame[2]) + ")");
  }
  check(ambit_calibration::decode_spec_raw_request(nullptr, &got) ==
                ambit_calibration::SPEC_REQUEST_REFUSED &&
            ambit_calibration::decode_spec_raw_request(one_shot, nullptr) ==
                ambit_calibration::SPEC_REQUEST_REFUSED,
        "missing buffers are refused");
}

void test_parse_unsigned_value() {
  uint32_t value = 7;
  check(ambit_calibration::parse_unsigned_value("65535", 0xFFFFU, &value) && value == 65535U,
        "the upper bound is inclusive");
  check(!ambit_calibration::parse_unsigned_value("65536", 0xFFFFU, &value) && value == 65535U,
        "a value above the bound is rejected and leaves the output alone");
  check(ambit_calibration::parse_unsigned_value(" 0 ", 10U, &value) && value == 0U,
        "an explicit zero with whitespace parses");
  const char *invalid[] = {"", " ", "abc", "1.5", "-1", "nan", "6x"};
  for (const char *text : invalid) {
    check(!ambit_calibration::parse_unsigned_value(text, 0xFFFFU, &value),
          std::string("invalid unsigned token is rejected: '") + text + "'");
  }
}

// The loop cmd 35 shipped with before it moved into spec_tier_chain(), copied
// verbatim (with its old tint and gain helpers inlined). The move must not change
// a single bit of chan[], par_tier2, par or clip_mask.
void reference_cmd35_chain(const uint16_t raw[10], uint8_t gain_low, uint8_t gain_high,
                           uint8_t atime, uint16_t astep, float par_slope,
                           float par_intercept, float chan[10], float *par_tier2_out,
                           float *par_out, uint16_t *clip_out) {
  const float tint_ms = ((float) atime + 1.0f) * ((float) astep + 1.0f) * 2.78e-3f;
  const float gain_lo = 0.5f * (float) (1UL << gain_low);
  const float gain_hi = 0.5f * (float) (1UL << gain_high);

  float par_tier2 = 0.0f;
  uint16_t clip_mask = 0;
  for (uint8_t i = 0; i < 10; i++) {
    const float gain = (i < 4) ? gain_lo : gain_hi;
    const float x = (float) raw[i] / (gain * tint_ms);
    float s = x - kSpecOffset[i];
    if (s < 0.0f) {
      s = 0.0f;
      clip_mask |= (uint16_t) (1U << i);
    }
    chan[i] = s * kSpecSens[i];
    par_tier2 += kParWeight[i] * s;
  }
  *par_out = par_slope * par_tier2 + par_intercept;
  *par_tier2_out = par_tier2;
  *clip_out = clip_mask;
}

void test_spec_tier_chain_matches_cmd35_reference() {
  const uint16_t raws[][10] = {
      {0, 0, 0, 0, 0, 0, 0, 0, 0, 0},                                   // dark: all clip
      {250, 445, 584, 667, 723, 695, 612, 389, 222, 2502},              // dim office
      {49999, 31000, 12, 1, 40000, 50000, 3, 27000, 15000, 50000},      // mixed, some at the rail
  };
  struct { uint8_t gl, gh, atime; uint16_t astep; } exposures[] = {
      {2, 2, 99, 499}, {3, 5, 29, 599}, {0, 10, 0, 999}, {10, 0, 99, 3599},
  };
  for (const auto &raw : raws) {
    for (const auto &e : exposures) {
      float ref_chan[10], ref_t2 = 0.0f, ref_par = 0.0f;
      uint16_t ref_clip = 0;
      reference_cmd35_chain(raw, e.gl, e.gh, e.atime, e.astep, 1.25f, -3.5f,
                            ref_chan, &ref_t2, &ref_par, &ref_clip);

      ambit_calibration::SpecTierResult got;
      ambit_calibration::spec_tier_chain(raw, e.gl, e.gh, e.atime, e.astep, kSpecOffset,
                                         kSpecSens, kParWeight, 1.25f, -3.5f, &got);
      bool same = got.par_tier2 == ref_t2 && got.par == ref_par && got.clip_mask == ref_clip;
      for (uint8_t i = 0; i < 10; i++) same = same && got.chan[i] == ref_chan[i];
      check(same, "spec_tier_chain is bit-identical to the shipped cmd 35 loop (gains " +
                      std::to_string(e.gl) + "/" + std::to_string(e.gh) + ", ATIME " +
                      std::to_string(e.atime) + ", ASTEP " + std::to_string(e.astep) + ")");
    }
  }
}

/* The property the whole feature rests on: one light, read at any exposure that
 * neither saturates nor starves a channel, gives the same chan[] and par. Counts
 * are synthesised from a fixed light in basic counts, quantised like the ADC,
 * and capped at full scale. Unequal bank gains are included, so a NIR/Clear bank
 * mix-up (they come from the HIGH read) fails here; the swapped-gain control
 * shows the test is sensitive to it. */
void test_spec_exposure_invariance() {
  const double x_true[10] = {0.9, 1.6, 2.1, 2.4, 2.6, 2.5, 2.2, 1.4, 0.8, 9.0};
  double s_true[10];
  double par_true = 0.0;
  for (uint8_t i = 0; i < 10; i++) {
    s_true[i] = x_true[i] - kSpecOffset[i];
    par_true += kParWeight[i] * s_true[i];
  }

  struct { uint8_t atime; uint16_t astep; } timings[] = {
      {99, 499}, {0, 999}, {9, 999}, {29, 599}, {99, 3599}, {255, 1405},
  };
  const double min_counts = 200.0;     // quantisation <= 0.25 %
  const double tolerance = 0.005;      // relative
  int checked = 0, checked_unequal = 0, swap_detected = 0;
  std::string first_failure;

  for (const auto &t : timings) {
    const double tint = ambit_calibration::spec_tint_ms(t.atime, t.astep);
    const double full_scale = ambit_calibration::spec_full_scale(t.atime, t.astep);
    for (uint8_t gl = 0; gl <= ambit_calibration::SPEC_GAIN_ORDINAL_MAX; gl++) {
      for (uint8_t gh = 0; gh <= ambit_calibration::SPEC_GAIN_ORDINAL_MAX; gh++) {
        if (!ambit_calibration::valid_spec_exposure(gl, t.atime, t.astep)) continue;

        uint16_t raw[10];
        bool usable = true;
        for (uint8_t i = 0; i < 10 && usable; i++) {
          const double gain = ambit_calibration::as7341_gain_multiplier(i < 4 ? gl : gh);
          const double counts = x_true[i] * gain * tint;
          if (counts < min_counts || counts >= full_scale) usable = false;
          else raw[i] = static_cast<uint16_t>(floor(counts + 0.5));
        }
        if (!usable) continue;

        ambit_calibration::SpecTierResult got;
        ambit_calibration::spec_tier_chain(raw, gl, gh, t.atime, t.astep, kSpecOffset,
                                           kSpecSens, kParWeight, 1.0f, 0.0f, &got);
        bool ok = got.clip_mask == 0 &&
                  fabs(got.par - par_true) <= tolerance * fabs(par_true);
        for (uint8_t i = 0; i < 10; i++) {
          const double expected = s_true[i] * kSpecSens[i];
          ok = ok && fabs(got.chan[i] - expected) <= tolerance * expected;
        }
        if (!ok && first_failure.empty()) {
          first_failure = "gains " + std::to_string(gl) + "/" + std::to_string(gh) +
                          ", ATIME " + std::to_string(t.atime) + ", ASTEP " +
                          std::to_string(t.astep);
        }
        checked++;

        if (gl != gh) {
          checked_unequal++;
          ambit_calibration::SpecTierResult swapped;
          ambit_calibration::spec_tier_chain(raw, gh, gl, t.atime, t.astep, kSpecOffset,
                                             kSpecSens, kParWeight, 1.0f, 0.0f, &swapped);
          const double nir_expected = s_true[8] * kSpecSens[8];
          if (fabs(swapped.chan[8] - nir_expected) > 0.1 * nir_expected) swap_detected++;
        }
      }
    }
  }
  check(first_failure.empty(),
        "chan[] and par are exposure-independent within quantisation; first failure: " +
            first_failure);
  check(checked >= 20, "the invariance grid exercises enough exposures (" +
                           std::to_string(checked) + ")");
  check(checked_unequal >= 10, "the grid includes unequal bank gains (" +
                                   std::to_string(checked_unequal) + ")");
  check(swap_detected == checked_unequal,
        "dividing NIR by the wrong bank's gain is caught on every unequal-gain case");
}

}  // namespace

int main() {
  test_legacy_defaults();
  test_explicit_zero_offsets_are_not_legacy_defaults();
  test_saved_six_channel_baseline();
  test_saturation_and_invalid_channel();
  test_coefficient_bounds();
  test_strict_baseline_parsing();
  test_baseline_vector_validation();
  test_spec_vector_bounds();
  test_par_scalar_bounds();
  test_par_weight_unset_detection();
  test_strict_calibration_float_parsing();
  test_wrap_safe_timeout();
  test_spec_exposure_bounds();
  test_configured_spec_exposure_bounds();
  test_spec_full_scale_and_tint();
  test_spec_gain_multiplier();
  test_spec_exposure_blob();
  test_spec_raw_request();
  test_parse_unsigned_value();
  test_spec_tier_chain_matches_cmd35_reference();
  test_spec_exposure_invariance();
  if (failures != 0) return 1;
  std::cout << "calibration tests passed\n";
  return 0;
}
