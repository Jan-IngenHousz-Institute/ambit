// SPDX-License-Identifier: CERN-OHL-S-2.0
// Copyright (c) 2026 Jan IngenHousz Institute

#include <assert.h>
#include <string.h>
#include <vector>

#include <Preferences.h>
#include <nvs.h>
#include "core.h"
#include "nvs1.h"
#include "src/as7341/spec_meas.h"

Preferences preferences;
void mlx_read_coe(int32_t *) {}

namespace {

esp_err_t open_result = ESP_OK;
esp_err_t read_result = ESP_OK;
std::vector<uint8_t> stored_blob;
bool handle_open = false;

void check_mode0_header(const ambit_calibration::SpecExposure &expected) {
  const uint8_t frame[8] = {35, 0, 0, 0, 0, 0, 0, 0};
  ambit_calibration::SpecExposure one_shot;
  const auto request = ambit_calibration::decode_spec_raw_request(frame, &one_shot);
  core_spectrum_t reading = {};
  core_read_spectrum(&reading, request, &one_shot);
  assert(reading.raw.gain_low == expected.gain);
  assert(reading.raw.gain_high == expected.gain);
  assert(reading.raw.atime == expected.atime);
  assert(reading.raw.astep == expected.astep);
  assert((reading.flags & (SPEC_FLAG_FAULT | SPEC_FLAG_ONE_SHOT_REFUSED)) == 0);
}

void check_reload(const ambit_calibration::SpecExposure &expected) {
  load_info_from_nvs(false);
  assert(!handle_open);
  assert(ambit_calibration::same_spec_exposure(spec_exposure_get(), expected));
  check_mode0_header(expected);
}

} // namespace

esp_err_t nvs_open(const char *name, nvs_open_mode_t mode, nvs_handle_t *handle) {
  assert(strcmp(name, "config") == 0 && mode == NVS_READONLY && !handle_open);
  if (open_result == ESP_OK) {
    handle_open = true;
    *handle = 1;
  }
  return open_result;
}

void nvs_close(nvs_handle_t handle) {
  assert(handle_open && handle == 1);
  handle_open = false;
}

esp_err_t nvs_get_blob(nvs_handle_t handle, const char *key, void *data, size_t *size) {
  assert(handle_open && handle == 1 && strcmp(key, "spec_exp") == 0);
  if (read_result != ESP_OK) return read_result;
  if (*size < stored_blob.size()) return ESP_ERR_NVS_INVALID_LENGTH;
  if (!stored_blob.empty()) memcpy(data, stored_blob.data(), stored_blob.size());
  *size = stored_blob.size();
  return ESP_OK;
}

void test_spec_exposure_nvs() {
  using ambit_calibration::SpecExposure;
  using ambit_calibration::SPEC_EXPOSURE_DEFAULT;
  const SpecExposure stored = {4, 49, 499};
  const std::vector<uint8_t> valid_blob = {4, 49, 0xf3, 0x01};
  const auto restore_valid_blob = [&] {
    open_result = ESP_OK;
    read_result = ESP_OK;
    stored_blob = valid_blob;
    check_reload(stored);
  };

  read_result = ESP_ERR_NVS_NOT_FOUND;
  check_reload(SPEC_EXPOSURE_DEFAULT);
  restore_valid_blob();

  open_result = ESP_FAIL;
  check_reload(stored);
  open_result = ESP_OK;
  read_result = ESP_FAIL;
  check_reload(stored);

  open_result = ESP_ERR_NVS_NOT_FOUND;
  check_reload(SPEC_EXPOSURE_DEFAULT);
  for (const esp_err_t bad_key : {ESP_ERR_NVS_NOT_FOUND, ESP_ERR_NVS_TYPE_MISMATCH}) {
    restore_valid_blob();
    read_result = bad_key;
    check_reload(SPEC_EXPOSURE_DEFAULT);
  }

  const std::vector<uint8_t> bad_blobs[] = {
      {4, 49, 0xf3},               // short blob
      {4, 49, 0xf3, 0x01, 0x00},   // oversized blob
      {6, 49, 0xf3, 0x01},         // pre-release 32x gain
      {4, 49, 0x01, 0x00},         // invalid integration
  };
  for (const auto &bad_blob : bad_blobs) {
    restore_valid_blob();
    stored_blob = bad_blob;
    check_reload(SPEC_EXPOSURE_DEFAULT);
    assert(stored_blob == bad_blob);
  }
}
