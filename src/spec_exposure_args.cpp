#include "spec_exposure_args.h"

#include <Arduino.h>
#include <string.h>

namespace {

constexpr size_t FIELD_MAX = 11;  // the console's exposure token buffer minus its NUL
constexpr size_t ARGS_MAX = 3 * FIELD_MAX + 2;
constexpr uint32_t INTER_BYTE_TIMEOUT_MS = 200;  // matches the console verb reader

}  // namespace

ambit_calibration::SpecRequestKind parse_spec_exposure_args(
    const char* args, size_t length, ambit_calibration::SpecExposure& exposure) {
  using namespace ambit_calibration;
  if (!args) return SPEC_REQUEST_CONFIGURED;
  if (length > ARGS_MAX || memchr(args, '\0', length)) return SPEC_REQUEST_REFUSED;

  uint32_t values[3];
  for (size_t field = 0; field < 3; ++field) {
    const char* comma = static_cast<const char*>(memchr(args, ',', length));
    if ((comma != nullptr) != (field < 2)) return SPEC_REQUEST_REFUSED;

    const size_t field_length = comma ? static_cast<size_t>(comma - args) : length;
    if (field_length == 0 || field_length > FIELD_MAX) return SPEC_REQUEST_REFUSED;

    char token[FIELD_MAX + 1];
    memcpy(token, args, field_length);
    token[field_length] = '\0';
    if (!parse_unsigned_value(token, SPEC_COUNT_MAX, &values[field])) {
      return SPEC_REQUEST_REFUSED;
    }

    if (comma) {
      args = comma + 1;
      length -= field_length + 1;
    }
  }

  if (!valid_spec_exposure(values[0], values[1], values[2])) return SPEC_REQUEST_REFUSED;
  exposure = {static_cast<uint8_t>(values[0]), static_cast<uint8_t>(values[1]),
              static_cast<uint16_t>(values[2])};
  return SPEC_REQUEST_ONE_SHOT;
}

ambit_calibration::SpecRequestKind read_spec_exposure_args(
    Stream& io, int command_delimiter, ambit_calibration::SpecExposure& exposure) {
  using namespace ambit_calibration;
  if (command_delimiter < 0 || command_delimiter == '\n') return SPEC_REQUEST_CONFIGURED;

  char args[ARGS_MAX];
  size_t length = 0;
  bool overflow = false;
  uint32_t last_byte = millis();
  while (millis() - last_byte <= INTER_BYTE_TIMEOUT_MS) {
    const int next = io.peek();
    if (next < 0) continue;
    if (next > 127) break;  // leave a binary frame for the router
    io.read();
    if (next == '\n' || next == '\r') {
      if (next == '\r' && io.peek() == '\n') io.read();
      if (overflow || (command_delimiter != ',' && command_delimiter != ':')) {
        return SPEC_REQUEST_REFUSED;
      }
      return parse_spec_exposure_args(args, length, exposure);
    }
    last_byte = millis();
    // Keep draining this command even after it outgrows the buffer.
    if (length < sizeof(args)) args[length++] = static_cast<char>(next);
    else overflow = true;
  }
  // A partial ASTEP can itself be a valid number. Only its line ending completes it.
  return SPEC_REQUEST_REFUSED;
}
