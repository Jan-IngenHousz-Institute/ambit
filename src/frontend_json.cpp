// frontend_json — wires the device's snapshot commands into the openJII protocol
// module (was frontend_cloud, gated on the deleted VARIANT_CLOUD). In the single
// image the main loop routes only '{'/'[' envelope traffic here; bare printable
// lines keep their legacy do_command console replies (that text console is what
// the openJII app driver and the Calibratron actually parse), and openJII LINE
// mode is intentionally unreachable — it had no live consumer.
//
// Measurement commands beyond arrun (q/mpf as one streamed JSON value per
// envelope position) remain separate work. D6 for arrun is resolved by the
// canonical ambit.trace/3 measurement object emitted from PAM.cpp.
#include <Arduino.h>
#include <ArduinoJson.h>
#include "openjii_proto.h"
#include "src/devices_init.h"
#include "src/adpd/u_adpd6100.h"
#include "src/as7341/spec_meas.h"
#include "src/mlx90632/u_mlx.h"
#include "nvs1.h"
#include "config.h"
#include "PAM.h"
#include "core.h"
#include "trace_v3.h"

extern ADPD6 adpd;   // defined in ambit-1.ino

// ── snapshot command handlers (command-as-root, §2.1) ───────────────────────

static void cmd_hello(const String& args, JsonVariant root) {
  root["device"]  = "Ambit";
  root["version"] = AMBIT_FW_VERSION;   // build-injected, same source as cmd 33/2 and text hello
  root["name"]    = ambit_calibration_local.ambit_name;
}

// INFO — the openJII generic-device identity contract, sent as
// `{"command":"INFO"}` by the platform's identifyDevice() second probe and
// answered as a bare `{"status":"success","data":{...}}` line (openjii_proto).
// This is the probe that decides whether a phone/PC on the USB console gets the
// Ambit driver: the first probe (`hello`) completes on the first '\n' it sees,
// so a boot banner (DTR/RTS reset on port open) or a "BAD COMMAND" reply to a
// half-eaten wake line makes it miss, and INFO is the only fallback before the
// host gives up and binds a raw generic connector. Field names are the host's
// GenericInfoResponse; device_type must lowercase to a known family ("ambit").
// device_id is the eFuse MAC in the same uppercase colon form as the trace's
// sensor_id so both identify the same unit. Keep the line short: the ambyte's
// `uart_query` bench tool caps a reply line at 255 bytes, and a dev build's
// git-describe version string is long.
static void cmd_INFO(const String& args, JsonVariant root) {
  char sensor_id[18];
  ambit_trace_v3::format_sensor_id(ESP.getEfuseMac(), sensor_id);
  root["device_name"]      = ambit_calibration_local.ambit_name;
  root["device_type"]      = "ambit";
  root["device_id"]        = sensor_id;
  root["firmware_version"] = AMBIT_FW_VERSION;
}

static void cmd_temp(const String& args, JsonVariant root) {
  double leaf, ambient, reflect;
  int16_t a1, a2, a3, a4;
  mlx_measure(&leaf, &ambient, &reflect, &a1, &a2, &a3, &a4);
  root["leaf"]    = leaf;
  root["ambient"] = ambient;
  root["reflect"] = reflect;
}

static void cmd_get_par(const String& args, JsonVariant root) {
  uint16_t spec[10];
  float par = get_PAR(spec);
  root["par_raw"] = par;
  JsonArray ch = root["channels"].to<JsonArray>();
  for (int i = 0; i < 10; i++) ch.add(spec[i]);
}

static void cmd_PAR(const String& args, JsonVariant root) {
  uint16_t spec[10];
  float par = get_PAR(spec) * ambit_calibration_local.spec_coef;
  root["par"] = par;
  JsonArray ch = root["channels"].to<JsonArray>();
  for (int i = 0; i < 10; i++) ch.add(spec[i]);
}

// ── AS7341 exposure and the cmd 35 mirror ───────────────────────────────────
// Read the three exposure tokens (gain ordinal, ATIME, ASTEP) strictly. arg_long's
// toInt() maps garbage to 0, and 0 is a valid gain (0.5x), so a typo would be
// accepted rather than refused. `present` is false when `args` is empty, which is
// how get_spec_raw tells "no one-shot requested" from "a bad one".
static bool arg_spec_exposure(const String& args, ambit_calibration::SpecExposure* out,
                              bool* present = nullptr) {
  String trimmed = args;
  trimmed.trim();
  if (present) *present = trimmed.length() > 0;

  uint32_t values[3] = {0};
  int start = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (start > (int)args.length()) return false;
    int end = args.indexOf(',', start);
    if (end < 0) end = args.length();
    if (!ambit_calibration::parse_unsigned_value(args.substring(start, end).c_str(),
                                                 ambit_calibration::SPEC_COUNT_MAX, &values[i])) {
      return false;
    }
    start = end + 1;
  }
  if (!ambit_calibration::valid_spec_exposure(values[0], values[1], values[2])) return false;
  out->gain  = (uint8_t) values[0];
  out->atime = (uint8_t) values[1];
  out->astep = (uint16_t) values[2];
  return true;
}

static void put_spec_exposure(JsonVariant root, const ambit_calibration::SpecExposure& e) {
  root["gain"]    = e.gain;
  root["atime"]   = e.atime;
  root["astep"]   = e.astep;
  root["tint_ms"] = ambit_calibration::spec_tint_ms(e.atime, e.astep);
}

// get_spec_exp: the exposure cmd 35 and get_spec_raw measure at.
static void cmd_get_spec_exp(const String& args, JsonVariant root) {
  put_spec_exposure(root, spec_exposure_get());
}

// set_spec_exp,<gain>,<atime>,<astep>: persisted in NVS, gain 8x at most (the
// configured bound in calibration_math.h; one-shots still reach 512x). The reply
// always carries the exposure now in effect, so a refused write still tells the
// host what is set.
static void cmd_set_spec_exp(const String& args, JsonVariant root) {
  ambit_calibration::SpecExposure e = ambit_calibration::SPEC_EXPOSURE_DEFAULT;
  if (!arg_spec_exposure(args, &e) || !ambit_calibration::valid_configured_spec_exposure(e)) {
    root["error"] = "bad_spec_exp";
    root["saved"] = false;
  } else {
    const esp_err_t err = save_spec_exposure(e);
    root["saved"] = (err == ESP_OK);
    if (err != ESP_OK) {
      root["error"]  = "spec_exp_save_failed";
      root["detail"] = esp_err_to_name(err);
    }
  }
  put_spec_exposure(root, spec_exposure_get());
}

// get_spec_raw[,<gain>,<atime>,<astep>]: cmd 35's reading under its field names.
// Arguments are a one-shot exposure; an invalid one sets flags bit 4 and the
// reading uses the configured exposure, exactly as cmd 35 does.
static void cmd_get_spec_raw(const String& args, JsonVariant root) {
  ambit_calibration::SpecExposure one_shot = ambit_calibration::SPEC_EXPOSURE_DEFAULT;
  bool present = false;
  const bool valid = arg_spec_exposure(args, &one_shot, &present);
  const ambit_calibration::SpecRequestKind request =
      !present ? ambit_calibration::SPEC_REQUEST_CONFIGURED
    : valid    ? ambit_calibration::SPEC_REQUEST_ONE_SHOT
               : ambit_calibration::SPEC_REQUEST_REFUSED;

  core_spectrum_t m;
  core_read_spectrum(&m, request, &one_shot);

  root["atime"]     = m.raw.atime;
  root["astep"]     = m.raw.astep;
  root["gain_low"]  = m.raw.gain_low;
  root["gain_high"] = m.raw.gain_high;
  root["flags"]     = m.flags;
  root["sat_mask"]  = m.raw.sat_mask;
  root["clip_mask"] = m.tier.clip_mask;
  JsonArray raw = root["raw"].to<JsonArray>();
  for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; i++) raw.add(m.raw.raw[i]);
  JsonArray chan = root["chan"].to<JsonArray>();
  for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; i++) chan.add(m.tier.chan[i]);
  root["par"]       = m.tier.par;
  root["par_tier2"] = m.tier.par_tier2;
}

// ── measurement command (one streamed JSON value per envelope slot) ─────────
// n-th comma token of `a` (token 0 is before the first comma).
static long arg_long(const String& a, uint8_t n, long def = 0) {
  int start = 0;
  for (uint8_t i = 0; i < n; i++) {
    start = a.indexOf(',', start);
    if (start < 0) return def;
    start++;
  }
  return a.substring(start).toInt();
}

// Parse comma-separated uint8 values from token index `from` into arr. Return
// capacity + 1 as soon as an extra token is seen so callers can distinguish an
// overlong payload without writing past the destination.
static size_t arg_array8(const String& a, uint8_t from, uint8_t* arr, size_t capacity) {
  size_t count = 0;
  int pos = 0;
  for (uint8_t i = 0; i < from; i++) {
    pos = a.indexOf(',', pos);
    if (pos < 0) return 0;
    pos++;
  }
  while (pos >= 0 && pos < (int)a.length()) {
    if (count >= capacity) return capacity + 1;
    int next = a.indexOf(',', pos);
    if (next < 0) next = a.length();
    arr[count++] = (uint8_t) a.substring(pos, next).toInt();
    pos = next + 1;
    if (next == (int)a.length()) break;
  }
  return count;
}

static constexpr long ARRUN_MIN_LEN = 1;
static constexpr long ARRUN_MAX_LEN = 16;

static constexpr bool valid_arrun_shape(long len, size_t parsed) {
  // Validate before multiplying: `len` comes from the wire and must not be
  // narrowed to uint8_t (or multiplied there) until its range is known.
  return len >= ARRUN_MIN_LEN && len <= ARRUN_MAX_LEN &&
         parsed == static_cast<size_t>(len) * 8U;
}

// There is no host/unit harness in this firmware. Keep the boundary contract
// compiler-checked, including the one-point request that exposed the regression.
static_assert(valid_arrun_shape(1, 8), "one-point arrun must be accepted");
static_assert(valid_arrun_shape(16, 128), "full arrun must be accepted");
static_assert(!valid_arrun_shape(0, 0), "empty arrun must be rejected");
static_assert(!valid_arrun_shape(17, 136), "oversized arrun must be rejected");
static_assert(!valid_arrun_shape(1, 128), "arrun byte count must match len");

// Parse "<len>,<persist>,<8*len array bytes>" — the shape arrun and arrunt share.
// On a bad shape writes {"error":"<bad_tag>"} to `out` and returns false.
static bool parse_arrun_args(const String& args, Print& out, const char* bad_tag,
                             uint8_t* len_out, uint8_t* persist_out, uint8_t arr[128]) {
  long requested_len = arg_long(args, 0);
  *persist_out = (uint8_t) arg_long(args, 1);
  if (requested_len < ARRUN_MIN_LEN || requested_len > ARRUN_MAX_LEN) {
    out.printf("{\"error\":\"%s\"}", bad_tag);
    return false;
  }
  const uint8_t len = static_cast<uint8_t>(requested_len);
  const size_t expected = static_cast<size_t>(len) * 8U;
  const size_t parsed = arg_array8(args, 2, arr, expected);
  if (!valid_arrun_shape(requested_len, parsed)) {
    out.printf("{\"error\":\"%s\"}", bad_tag);
    return false;
  }
  *len_out = len;
  return true;
}

// arrun,<len>,<persist>,<8*len array bytes> — runs an array-mode measurement and
// emits one canonical ambit.trace/3 object. run_arr_type1's json_output path
// writes it to Serial, the stream owned by the openJII envelope writer.
static void cmd_arrun(const String& args, Print& out) {
  uint8_t len = 0, persist = 0;
  uint8_t arr[128] = {0};
  if (!parse_arrun_args(args, out, "bad_arrun", &len, &persist, arr)) return;

  ambit_trace_v3::RunCounts counts;
  if (!ambit_trace_v3::validate_run_protocol(
          arr, len, MAX_DATACLASS_SIZE - 1U, &counts)) {
    // A stream handler owes the envelope exactly one complete value. Reject
    // decoded semantic errors before configuration or measurement so failures
    // cannot divide by zero or leave a missing/partial set element.
    out.print("{\"error\":\"bad_arrun\"}");
    return;
  }

  if (!adpd_gains_config.init)   adpd_gains_config.init = true;
  if (!adpd_current_config.init) adpd_current_config.init = true;
  if (adpd_mode != ADPD_CONFIG_MODE::ARRAY_MODE1) {
    conf_slow_FR_1();
    adpd_mode = ADPD_CONFIG_MODE::ARRAY_MODE1;
  }
  CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;   // no inline plotting; JSON emitted at the end
  if (run_arr_type1(len, arr, persist, false, true) != 0) {
    // run_arr_type1 emits nothing until a successful run is serialized, so an
    // allocation/measurement failure can still fulfill the one-value contract.
    out.print("{\"error\":\"bad_arrun\"}");
  }
}

// arrunt,<len>,<persist>,<8*len array bytes> — same payload and same JSON object as
// arrun, acquired with the exact-N EXT_SYNC engine (plans/DETERMINISTIC_ADPD.md):
// exactly num_ptx LED sequences per line. The run prints the object itself on
// success and nothing on failure, so the error envelope below is never mixed with
// data. `code` is ArrTriggerResult (PAM.h).
static void cmd_arrunt(const String& args, Print& out) {
  uint8_t len = 0, persist = 0;
  uint8_t arr[128] = {0};
  if (!parse_arrun_args(args, out, "bad_arrunt", &len, &persist, arr)) return;

  if (!adpd_gains_config.init)   adpd_gains_config.init = true;
  if (!adpd_current_config.init) adpd_current_config.init = true;
  CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;   // no inline plotting; JSON emitted at the end
  const int rc = core_run_array_triggered(len, arr, persist, false, true);
  if (rc != ARR_TRIG_OK) out.printf("{\"error\":\"arrunt_failed\",\"code\":%d}", rc);
}

// ── config setters (snapshot: ack with the applied values; command-as-root) ──
// 0-indexed values; they take effect on the next run (core marks config dirty).
static void cmd_set_currents(const String& args, JsonVariant root) {
  core_set_currents((uint8_t) arg_long(args, 0), (uint8_t) arg_long(args, 1), (uint8_t) arg_long(args, 2));
  root["I620"] = adpd_current_config.I620;
  root["I720"] = adpd_current_config.I720;
  root["IR"]   = adpd_current_config.IR;
}

static void cmd_set_gains(const String& args, JsonVariant root) {
  core_set_gains((uint8_t) arg_long(args, 0), (uint8_t) arg_long(args, 1), (uint8_t) arg_long(args, 2),
                 (uint8_t) arg_long(args, 3), (uint8_t) arg_long(args, 4), (uint8_t) arg_long(args, 5));
  root["Fluo"]    = adpd_gains_config.Fluo;
  root["FluoRef"] = adpd_gains_config.FluoRef;
  root["IR"]      = adpd_gains_config.IR;
  root["IRRef"]   = adpd_gains_config.IRRef;
  root["Sun"]     = adpd_gains_config.Sun;
  root["Leaf"]    = adpd_gains_config.Leaf;
}

// ── config getters (read back the staged config; command-as-root) ───────────
static void cmd_get_currents(const String& args, JsonVariant root) {
  root["I620"] = adpd_current_config.I620;
  root["I720"] = adpd_current_config.I720;
  root["IR"]   = adpd_current_config.IR;
}

static void cmd_get_gains(const String& args, JsonVariant root) {
  root["Fluo"]    = adpd_gains_config.Fluo;
  root["FluoRef"] = adpd_gains_config.FluoRef;
  root["IR"]      = adpd_gains_config.IR;
  root["IRRef"]   = adpd_gains_config.IRRef;
  root["Sun"]     = adpd_gains_config.Sun;
  root["Leaf"]    = adpd_gains_config.Leaf;
}

// Register the openJII envelope surface. Called once from setup() in
// ambit-1.ino; the device init itself lives there (single shared boot path).
// No printf/markers here: UART0 is the protocol port, and ASCII in front of a
// binary frame breaks the Ambyte session.
void frontend_json_register() {
  ojii::identity({ "Ambit", AMBIT_FW_VERSION, AMBIT_FW_VERSION });
  ojii::on("hello",   cmd_hello);
  ojii::on("INFO",    cmd_INFO);    // identifyDevice() probe 2 ({"command":"INFO"})
  ojii::on("temp",    cmd_temp);
  ojii::on("get_par", cmd_get_par);
  ojii::on("PAR",     cmd_PAR);
  ojii::on("get_spec_exp", cmd_get_spec_exp);
  ojii::on("set_spec_exp", cmd_set_spec_exp);
  ojii::on("get_spec_raw", cmd_get_spec_raw);
  ojii::on("set_currents", cmd_set_currents);
  ojii::on("set_gains",    cmd_set_gains);
  ojii::on("get_currents", cmd_get_currents);
  ojii::on("get_gains",    cmd_get_gains);
  ojii::on_stream("arrun", cmd_arrun);
  ojii::on_stream("arrunt", cmd_arrunt);
}
