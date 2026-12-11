
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <limits.h>

#include "serial.h"
#include "src/mlx90632/u_mlx.h"
#include "src/as7341/spec_meas.h"
#include "data_utils.h"
#include "PAM.h"
#include "core.h"
#include "nvs1.h"
#include "spec_exposure_args.h"
#include <Preferences.h>

int check_connections();
extern Preferences preferences;
extern bool FLAG_DEICE;
static const char* TAG1 = "do_Cmd";

constexpr unsigned hash(const char *string)
{
 return *string == 0 ? 17325 : *string + (*string * hash(string+1));
}

/* Read a ten-element float vector as comma-separated text, the same shape as
 * set_baseline. Strictly parsed: par_weight takes 0.0 as both its shipping
 * default and a legitimate fitted value, so the loose Serial_Input_Double idiom
 * — which cannot separate a deliberate zero from a strtod parse failure — is
 * not good enough here. Consumes all ten tokens before returning either way, so
 * a rejected line does not leave half a vector in the input buffer. */
static bool read_spec_vector(float values[ambit_calibration::SPEC_CHANNEL_COUNT]){
  bool valid = true;
  for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; ++i){
    char token[25] = {0};
    Serial_Input_Chars(token, ",", 10, sizeof(token) - 1);
    if (!ambit_calibration::parse_calibration_float(token, &values[i])) valid = false;
  }
  return valid;
}

static void report_spec_save(const char *what, esp_err_t err){
  if (err == ESP_OK) Serial.printf("%s saved and verified\n", what);
  else Serial.printf("%s save failed: %s\n", what, esp_err_to_name(err));
}

/* Both arrun and arrunt use exact-N EXT_SYNC pacing. Keep the console's
 * 16-slot protocol and output modes, and report errors explicitly: logging is
 * compiled out, so a silent failure looks like a hung device to the host. */
static void console_arrunt(const char* command = "arrunt"){
  long requested_len = Serial_Input_Long(",", 10);
  uint8_t persist = (uint8_t) Serial_Input_Long(",", 10);
  if (requested_len < 1 || requested_len > 16){
    Serial.printf("ERROR %s %d\n", command, (int) ARR_TRIG_BAD_LINE);
    return;
  }
  const uint8_t len = (uint8_t) requested_len;
  uint8_t arr[128] = {0};
  for (uint8_t i = 0; i < len; i++){
    for (uint8_t j = 0; j < 8; j++){
      arr[i * 8 + j] = (uint8_t) Serial_Input_Long(",", 10);
    }
  }
  const int rc = core_run_array_triggered(16, arr, persist, false);
  if (rc != ARR_TRIG_OK) Serial.printf("ERROR %s %d\n", command, rc);
}

/* ── Actinic modulation (frequency response): fwav / frun / fdump ─────────────────────
 * Text adapter for fmod_* (PAM.h). The table travels as hex, two digits per level, in
 * chunks of at most FMOD_CHUNK_MAX levels: one chunk line (≈210 bytes) stays inside the
 * 256-byte UART RX buffer even if the loop is slow to start reading, and the host waits for
 * each "fwav:" reply before sending the next chunk (flow control without a protocol). The
 * running CRC-32 in the reply is zlib's, so the host can verify the whole table. */
#define FMOD_CHUNK_MAX 96

static int hex_nibble(char c){
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// fwav,<total>,<offset>,<hex levels>: offset 0 starts a new table (total 0 frees it).
static void console_fwav(void){
  const long total  = Serial_Input_Long(",", 10);
  const long offset = Serial_Input_Long(",", 10);
  char hex[2 * FMOD_CHUNK_MAX + 4] = {0};
  Serial_Input_Chars(hex, ",", 10, sizeof(hex) - 1);
  const size_t len = strlen(hex);
  uint8_t levels[FMOD_CHUNK_MAX];
  bool ok = total >= 0 && total <= FMOD_MAX_SAMPLES && offset >= 0 && offset <= total &&
            (len % 2) == 0 && len / 2 <= FMOD_CHUNK_MAX;
  for (size_t i = 0; ok && i < len / 2; i++){
    const int hi = hex_nibble(hex[2 * i]), lo = hex_nibble(hex[2 * i + 1]);
    if (hi < 0 || lo < 0) ok = false;
    else levels[i] = (uint8_t)((hi << 4) | lo);
  }
  const int rc = ok ? fmod_table_put((uint16_t) total, (uint16_t) offset, levels, (uint16_t)(len / 2))
                    : FMOD_BAD_ARG;
  if (rc == FMOD_OK){
    Serial.printf("fwav: total=%u filled=%u crc=%08x\n", fmod_table_total(), fmod_table_filled(),
                  (unsigned) fmod_table_crc());
  }else{
    Serial.printf("ERROR fwav %d total=%ld offset=%ld hex_len=%u\n", rc, total, offset, (unsigned) len);
  }
  Serial.flush();
}

// The whole result block of the last run: header lines, CSV, "frun end". frun prints it once
// after the run; fdump prints it again (a host that lost part of the transfer re-reads it).
//   t of sample k = k·period_us + late_us (µs from the first edge's slot)
//   act_mA = actinic held during sample k (the carrier); w_us = completion of the write
//   issued after sample k (µs after its edge, -1 = no level change)
// A run with the original options (one repeat, stored, no far-red) prints exactly what frun
// always printed: notebook helpers and fmod_hwtest.py parse it. Any other run adds one
// "frun_ext:" line after "frun_writes:". A stream's rows went out during the run and are not
// kept; an average prints one row of 64-bit sums per table position (mean = sum / count).
static const char* const kFmodCsv6 = "idx,act_mA,late_us,w_us,sun,leaf,s_dark,s_lit,r_dark,r_lit";
static const char* const kFmodCsv8 = "idx,act_mA,late_us,w_us,sun,leaf,s_dark,s_lit,r_dark,r_lit,s730,r730";
static const char* const kFmodAvg6 = "pos,act_mA,count,sum_sun,sum_leaf,sum_s_dark,sum_s_lit,sum_r_dark,sum_r_lit";
static const char* const kFmodAvg8 = "pos,act_mA,count,sum_sun,sum_leaf,sum_s_dark,sum_s_lit,sum_r_dark,sum_r_lit,"
                                     "sum_s730,sum_r730";

// One CSV row of a stored or streamed sample (the same bytes either way).
static void console_fmod_row(char* line, size_t cap, uint32_t k, uint16_t ma, int32_t late, int32_t w,
                             const uint32_t* r, uint8_t values){
  int pos = snprintf(line, cap, "%u,%u,%d,%d", (unsigned) k, ma, (int) late, (int) w);
  for (uint8_t v = 0; v < values && pos > 0 && pos < (int) cap; v++)
    pos += snprintf(line + pos, cap - pos, ",%u", (unsigned) r[v]);
}

// ",<v>" in decimal: the sums of an average are 64-bit, and printf's %llu is not something
// to rely on across newlib builds.
static int console_append_u64(char* line, size_t cap, int pos, uint64_t v){
  char tmp[21];
  int i = 20;
  tmp[20] = 0;
  do { tmp[--i] = (char)('0' + (int)(v % 10)); v /= 10; } while (v != 0);
  return pos + snprintf(line + pos, cap - pos, ",%s", tmp + i);
}

static void console_fmod_dump(void){
  const fmod_info_t& f = fmod_info();
  Serial.printf("frun: n=%u got=%u period_us=%u slots=%u wdelay_us=%u persist=%u quiet=%u rc=%d crc=%08x "
                "led_end_mA=%u\n",
                f.n, (unsigned) f.got, (unsigned) f.period_us, f.slots, (unsigned) f.wdelay_us, f.persist, f.quiet,
                f.rc, (unsigned) f.table_crc, f.led_end_ma);
  Serial.printf("frun_writes: writes=%u errors=%u write_min_us=%u write_max_us=%u guard_late=%u max_late_us=%u\n",
                (unsigned) f.writes, (unsigned) f.write_errors, (unsigned) f.write_min_us,
                (unsigned) f.write_max_us, (unsigned) f.guard_late, (unsigned) f.max_late_us);
  if (fmod_extended(f)){
    Serial.printf("frun_ext: repeats=%u out=%u total=%u farred=%u fr_reps=%u fr_train_us=%u fr_on=%.4f "
                  "floor_us=%u sink_us=%u sink_max_us=%u rows=%u\n",
                  (unsigned) f.repeats, f.out, (unsigned) f.total, f.farred, f.fr_reps, (unsigned) f.fr_train_us,
                  (double) f.fr_on, (unsigned) f.floor_us, (unsigned) f.sink_us, (unsigned) f.sink_max_us,
                  (unsigned) f.rows);
  }
  if (f.out == FMOD_OUT_AVERAGE){
    Serial.println(f.values == 8 ? kFmodAvg8 : kFmodAvg6);
    char line[200];
    for (uint32_t p = 0; p < f.rows; p++){
      uint16_t ma = 0;
      uint32_t count = 0;
      const uint64_t* s = NULL;
      if (!fmod_average((uint16_t) p, &ma, &count, &s)) break;
      int pos = snprintf(line, sizeof(line), "%u,%u,%u", (unsigned) p, ma, (unsigned) count);
      for (uint8_t v = 0; v < f.values && pos > 0 && pos < (int) sizeof(line); v++)
        pos = console_append_u64(line, sizeof(line), pos, s[v]);
      Serial.println(line);
    }
  }else if (f.out == FMOD_OUT_STORE){
    Serial.println(f.values == 8 ? kFmodCsv8 : kFmodCsv6);
    char line[128];
    for (uint32_t k = 0; k < f.got; k++){
      uint16_t ma = 0;
      int32_t late = 0, w = 0;
      const uint32_t* r = NULL;
      if (!fmod_sample(k, &ma, &late, &w, &r)) break;
      console_fmod_row(line, sizeof(line), k, ma, late, w, r, f.values);
      Serial.println(line);
    }
  }
  Serial.println("frun end");
  Serial.flush();
}

// ── Fast reply baud (frun / fdump option) ──────────────────────────────────────────────────
// UART0 stays at 115200: the Ambyte wire, the boot banner and every other verb. A frun or fdump
// that asks for `baud` runs only its own reply at that speed, so a stream can go several times
// faster and a stored run's rows come back in a fraction of the time. Handshake, because the
// host can only change its port once it knows: the device prints "frun_baud: <baud>" at 115200,
// switches, and waits up to kBaudAckMs for 'G' at the new speed (any other byte is dropped).
// No 'G': back to 115200, "ERROR frun_baud <baud>", and the reply goes on at 115200 (a stream is
// called off before any light: its rows were budgeted for the faster line). After the reply's
// last line the device flushes and returns to 115200; the host switches back once it has read
// that line. A host that vanishes during an open-ended stream: any byte, at any baud, aborts the
// run, and the device ends up at 115200 again. A stored or averaged run switches only after the
// run (the measurement never waits on the host); a refusal before any sample never switches.
static constexpr uint32_t kConsoleBaud  = 115200;
static constexpr uint32_t kReplyBaudMax = 4000000;   // CH9102 bridge limit (the C3 UART does 5 M)
static constexpr uint32_t kBaudAckMs    = 2000;
static uint32_t g_reply_baud = kConsoleBaud;          // the speed the current reply runs at

static bool console_baud_up(uint32_t baud){
  if (baud == kConsoleBaud || baud == g_reply_baud) return true;
  Serial.printf("frun_baud: %u\n", (unsigned) baud);
  Serial.flush();
  Serial.updateBaudRate(baud);
  while (Serial.available() > 0) Serial.read();
  const uint32_t t0 = millis();
  while (millis() - t0 < kBaudAckMs){
    if (Serial.available() > 0 && Serial.read() == 'G'){
      g_reply_baud = baud;
      return true;
    }
    delay(1);
  }
  Serial.updateBaudRate(kConsoleBaud);
  delay(5);
  while (Serial.available() > 0) Serial.read();
  Serial.printf("ERROR frun_baud %u\n", (unsigned) baud);
  Serial.flush();
  return false;
}

static void console_baud_down(void){
  if (g_reply_baud == kConsoleBaud) return;
  Serial.flush();                       // the last line has left the FIFO and the shift register
  Serial.updateBaudRate(kConsoleBaud);
  g_reply_baud = kConsoleBaud;
}

// ── STREAM sink: the header before any light, then one row per sample as it is acquired ──
// Each row is flushed before the sink returns: the core may light-sleep next (a sleeping UART
// loses what is still in its FIFO), as arrun's plot sink does (pam_store_type1_sample), and the
// next ADPD sequence never runs while the console line toggles.
struct console_stream_ctx_t {
  bool begun;     // the header went out: the reply must end with the summary block
  uint32_t baud;  // reply speed (handshake in begin)
};

static bool console_stream_begin(void* ctx){
  console_stream_ctx_t* c = (console_stream_ctx_t*) ctx;
  if (!console_baud_up(c->baud)) return false;
  const fmod_info_t& f = fmod_info();
  Serial.printf("frun_stream: n=%u repeats=%u total=%u period_us=%u slots=%u wdelay_us=%u persist=%u quiet=%u "
                "crc=%08x farred=%u fr_reps=%u fr_train_us=%u fr_on=%.4f floor_us=%u sink_us=%u\n",
                f.n, (unsigned) f.repeats, (unsigned) f.total, (unsigned) f.period_us, f.slots,
                (unsigned) f.wdelay_us, f.persist, f.quiet, (unsigned) f.table_crc, f.farred, f.fr_reps,
                (unsigned) f.fr_train_us, (double) f.fr_on, (unsigned) f.floor_us, (unsigned) f.sink_us);
  Serial.println(f.values == 8 ? kFmodCsv8 : kFmodCsv6);
  Serial.flush();
  c->begun = true;
  return true;
}

static void console_stream_sample(void* ctx, uint32_t k, uint16_t act_ma, int32_t late_us, int32_t w_us,
                                  const uint32_t* raw, uint8_t values){
  (void) ctx;
  char line[128];
  console_fmod_row(line, sizeof(line), k, act_ma, late_us, w_us, raw, values);
  Serial.println(line);
  Serial.flush();
}

// The time one streamed row may take: its longest possible length at the reply baud (10 bits per
// character) plus the formatting and the call. Longest row: the last index (10 digits when the
// run is open-ended), act_mA (≤ 3), late_us (5: a run that keeps time stays below 100 µs, and
// one that does not shows it in late_us anyway), w_us (6: the write ends within the far-red
// train's 0.7 s + one write, or later only with a write delay that long), every raw word at 8
// digits (24-bit FIFO samples), the commas and CRLF. It must not depend on the period: the
// engine adds it to the period floor, and a host that asks for the floor must get one it can
// then run at. A stream that cannot keep its grid is refused instead of run late.
static constexpr uint32_t kStreamCallUs = 200;
static uint8_t console_dec_digits(uint32_t v){
  uint8_t d = 1;
  while (v >= 10){ v /= 10; d++; }
  return d;
}
static uint32_t console_stream_row_us(uint32_t total, uint32_t wdelay_us, uint8_t values, uint32_t baud){
  const uint32_t w_max = wdelay_us > 999000 ? wdelay_us + 1000 : 999999;
  const uint32_t chars = (total ? console_dec_digits(total - 1) : 10) + 1 + 3 + 1 + 5 + 1 +
                         console_dec_digits(w_max) + (uint32_t) values * 9 + 2;
  return (uint32_t)((uint64_t) chars * 10 * 1000000 / baud) + kStreamCallUs;
}

// An optional trailing argument: false when absent (no token, or an empty one, so a host can
// skip it); *ok cleared when present but not a plain unsigned decimal. The four original
// arguments keep Serial_Input_Long (a missing one reads as 0, which is their default); the new
// ones must tell "absent" from 0, because repeats 0 means "until aborted".
static bool console_opt_ulong(unsigned long* v, bool* ok){
  char tok[25] = {0};
  Serial_Input_Chars(tok, ",", 10, sizeof(tok) - 1);
  if (tok[0] == 0) return false;
  char* end = NULL;
  const unsigned long x = strtoul(tok, &end, 10);
  if (!isdigit((unsigned char) tok[0]) || *end != 0 || x == ULONG_MAX) *ok = false;   // ULONG_MAX: overflow
  else *v = x;
  return true;
}

// The optional reply baud: absent or 0 = 115200 (no switch); otherwise 115200..kReplyBaudMax.
static bool console_opt_baud(unsigned long* baud, bool* ok){
  const bool has = console_opt_ulong(baud, ok);
  if (has && *baud == 0) *baud = kConsoleBaud;
  if (has && (*baud < kConsoleBaud || *baud > kReplyBaudMax)) *ok = false;
  return has;
}

// frun,<period_us>[,<slots 2|3>][,<wdelay_us>][,<persist 0|1>][,<repeats>][,<out 0|1|2>][,<farred 0|1>][,<baud>]
//   repeats  plays of the table (default 1); 0 = until the host aborts (out 1 or 2 only)
//   out      0 store (default, ≤ 1999 samples, printed after the run), 1 stream (one row per
//            sample as it is acquired), 2 average (one row of sums per table position)
//   farred   1 = far-red treatment slots on, at the far-red current of set_currents; needs slots
//            3 (slots 0 then means 3)
//   baud     reply speed (default / 0: 115200): "frun_baud:" handshake (above), then the reply at
//            that speed and back to 115200 after its last line. A stream's floor counts its rows
//            at this speed.
// Refusals before any sample answer one "ERROR frun <rc>" line (with the shortest accepted
// period when a new argument was given); an aborted or failed run still dumps what it got.
// Abort: any byte from the host ('\n' recommended, it is ignored by the console), repeated
// until the reply starts (a stored or averaged run) or the summary does (a stream): a byte that
// lands while the core light-sleeps between samples can be lost without waking it.
static void console_frun(void){
  const long period  = Serial_Input_Long(",", 10);
  const long slots   = Serial_Input_Long(",", 10);
  const long wdelay  = Serial_Input_Long(",", 10);
  const long persist = Serial_Input_Long(",", 10);
  unsigned long repeats = 1, out = FMOD_OUT_STORE, farred = 0, baud = kConsoleBaud;
  bool ok = true;
  const bool has_repeats = console_opt_ulong(&repeats, &ok);
  const bool has_out     = console_opt_ulong(&out, &ok);
  const bool has_farred  = console_opt_ulong(&farred, &ok);
  const bool has_baud    = console_opt_baud(&baud, &ok);
  const bool ext = has_repeats || has_out || has_farred || has_baud;
  if (period <= 0 || slots < 0 || slots > 3 || wdelay < 0 || persist < 0 || persist > 1 ||
      !ok || out > FMOD_OUT_AVERAGE || farred > 1 || repeats > UINT32_MAX){
    if (ext){
      Serial.printf("ERROR frun %d period_us=%ld slots=%ld wdelay_us=%ld persist=%ld repeats=%lu out=%lu "
                    "farred=%lu", (int) FMOD_BAD_ARG, period, slots, wdelay, persist, repeats, out, farred);
      if (has_baud) Serial.printf(" baud=%lu", baud);
      Serial.println();
    }else{
      Serial.printf("ERROR frun %d period_us=%ld slots=%ld wdelay_us=%ld persist=%ld\n", (int) FMOD_BAD_ARG,
                    period, slots, wdelay, persist);
    }
    Serial.flush();
    return;
  }
  fmod_params_t p;
  p.period_us = (uint32_t) period;
  p.slots     = (uint8_t)(slots ? slots : (farred ? 3 : 2));
  p.wdelay_us = (uint32_t) wdelay;
  p.persist   = persist == 1;
  p.repeats   = (uint32_t) repeats;
  p.out       = (uint8_t) out;
  p.farred    = farred == 1;
  if (p.out == FMOD_OUT_STREAM){
    const uint64_t total = (uint64_t) fmod_table_total() * p.repeats;
    p.sink_us = console_stream_row_us(total > UINT32_MAX ? 0 : (uint32_t) total, p.wdelay_us,
                                      (uint8_t)(p.slots == 3 ? 8 : 6), (uint32_t) baud);
  }
  console_stream_ctx_t ctx = { false, (uint32_t) baud };
  const fmod_sink_t sink = { console_stream_begin, console_stream_sample, &ctx };
  const int rc = fmod_run(p, true, &sink);
  if (ctx.begun){             // a stream: header and rows are out, the summary closes it
    console_fmod_dump();
    console_baud_down();
    return;
  }
  if (rc != FMOD_OK && fmod_info().got == 0){
    // floor_us only when the period was the reason (an option refusal leaves it unknown).
    const fmod_info_t& f = fmod_info();
    if (ext && rc == FMOD_BAD_ARG && f.floor_us > f.period_us)
      Serial.printf("ERROR frun %d floor_us=%u\n", rc, (unsigned) f.floor_us);
    else Serial.printf("ERROR frun %d\n", rc);
    Serial.flush();
    return;
  }
  console_baud_up((uint32_t) baud);      // refused by the host: the reply goes out at 115200
  console_fmod_dump();
  console_baud_down();
}

// fdump[,<baud>]: the last result block again, at that reply speed (handshake as frun).
static void console_fdump(void){
  unsigned long baud = kConsoleBaud;
  bool ok = true;
  console_opt_baud(&baud, &ok);
  if (!ok){
    Serial.printf("ERROR fdump %d baud=%lu\n", (int) FMOD_BAD_ARG, baud);
    Serial.flush();
    return;
  }
  console_baud_up((uint32_t) baud);
  console_fmod_dump();
  console_baud_down();
}

void do_command(char *choose, int delimiter){

    int setting;
  // char choose[50]; //buffer to hold commands

  //Serial_Input_Chars(choose, "+", 500, sizeof(choose) - 1);

  for (unsigned i = 0; i < strlen(choose); ++i) {   // remove ctrl characters
    if (!isprint(choose[i]))
      choose[i] = 0;
  }

  if (strlen(choose) < 1) {         // short or null command, quietly ignore it
    return;
  }

  if (!isalnum(choose[0])) {
    // Serial_Printf("error: not a-n\n");
    return;                         // go read another command
  }

  unsigned val;                     // we accept int or alpha commands
  if (isdigit(choose[0])) {
    val = atoi(choose);
  }
  else {
    val = hash(choose);             // convert alpha command to an int
  }


  //Serial.printf("cmd: %s\n", choose);
  // process single commands
  switch (val) {
    case hash("hello"):
     {
      // "NEW" and "Ready" are the sentinels the openJII app driver and the
      // Calibratron match (substring / \bready\b); the name and FW:<semver>
      // tokens are additive, both hosts tolerate them.
      Serial.print("NEW ");
      Serial.print(ambit_calibration_local.ambit_name);
      Serial.print(" Ready FW:");
      Serial.println(AMBIT_FW_VERSION);
    }
      break;

    int external_trigger_run(void);
    case hash("ww"):
     {
      Serial.println("Start");
      external_trigger_run();
      Serial.println("Exit");

    }                                                                   
      break;

    int external_trigger_run_Flash(unsigned int gate_time, unsigned int dt, const uint16_t num);
    case hash("ff"):
     {
      unsigned int t = Serial_Input_Long(",", 10);
      unsigned int dt = Serial_Input_Long(",", 10);
      unsigned int num = Serial_Input_Long(",", 10);
      external_trigger_run_Flash(t, dt, num);

    }                                                                   
      break;



    case hash("set_currents"):
     {
      uint8_t i620 = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t i720 = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t ir   = (uint8_t) Serial_Input_Long(",", 10);
      core_set_currents(i620, i720, ir);
      Serial.printf("Currents set to %d, %d, %d\n", adpd_current_config.I620, adpd_current_config.I720, adpd_current_config.IR);
     }                                                
    break;  

    case hash("set_gains"):
     {
      uint8_t fluo    = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t fluoRef = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t ir      = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t irRef   = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t sun     = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t leaf    = (uint8_t) Serial_Input_Long(",", 10);
      core_set_gains(fluo, fluoRef, ir, irRef, sun, leaf);
      Serial.printf("Gains set to %d, %d, %d, %d, %d, %d\n", adpd_gains_config.Fluo, adpd_gains_config.FluoRef, adpd_gains_config.IR, adpd_gains_config.IRRef, adpd_gains_config.Sun, adpd_gains_config.Leaf);
     }                                                
    break;  

    case hash("mlxee"):     // mlxee,<reps>: MLX90632 EEPROM calibration block + boot constants
      mlx_dump_eeprom((uint8_t) Serial_Input_Long(",", 10));
      break;

#ifdef AMBIT_DIAG_MLX
    case hash("mlxfail"):   // mlxfail,<n>: fail the next n MLX register reads, then re-run mlx_init()
    {
      mlx_diag_fail_reads((uint16_t) Serial_Input_Long(",", 10));
      const bool ok = mlx_init();
      Serial.printf("mlxfail: init=%d valid=%d fail_reads_left=%u\n", ok, mlx_calibration_valid(),
                    mlx_diag_fail_reads_left());
    }
      break;
#endif

    case hash("mlx"):
    { 
      unsigned int timer = millis();
      for (uint8_t i = 0; i < 100; i++){
        Serial.println(mlx_measure());
      }
      Serial.printf("Spend %f ms per measurement", (millis() - timer)/100.0);
    }    
    break;

    case hash("temp"):
    { 
      // uint32_t ret;
      // uint8_t mode = 5;
      // float_t temp = 0.0;


      // ret = PAM_get_env(0, 500);
      // Serial.print(PAM_retrieve_env(ret, &mode));
      // Serial.printf(" %d \n", mode);

      // ret = PAM_get_env(4, 600);
      // Serial.println(PAM_retrieve_env(ret, &mode, &temp));
      // Serial.printf(" %d %f \n", mode, temp);
      double obj,amb,obj_r;
      int16_t a1,a2,a3,a4;

      mlx_measure(&obj, &amb, &obj_r, &a1, &a2, &a3, &a4);
      Serial.printf("%.4f\t%.4f\t%.4f\n", obj, amb, obj_r);


    }    
    break;

    case hash("clean_nvs"):
    {
      nvs_flash_erase();
      nvs_flash_init();
      Serial.println("NVS cleaned");
    }
    break;

    case hash("baseline"):
    {
      uint8_t c = Serial_Input_Long(",", 10);
      int acquisition_err = conf_slow_FR_1(100, 20, 0, 1, 5, 5, 1, 5, 5);
      uint32_t ret[6] = {0};
      if (acquisition_err == 0) acquisition_err = fluor_offset(ret);
      if (acquisition_err != 0){
        Serial.printf("Baseline acquisition failed: %d\n", acquisition_err);
        break;
      }
      Serial.printf("%d,%d,%d,%d,%d,%d\n", ret[0], ret[1], ret[2], ret[3], ret[4], ret[5]);
      if (c == 1){
        if (ret[0] > ambit_calibration::MAX_S630_BASELINE){
          Serial.println("Baseline too high");
          break;
        }
        esp_err_t baseline_err = save_adpd_baseline(ret);
        if (baseline_err == ESP_OK) Serial.println("Baseline saved and verified");
        else Serial.printf("Baseline save failed: %s\n", esp_err_to_name(baseline_err));
      }
    }
    break;

    case hash("set_baseline"):
    {
      uint32_t values[ambit_calibration::CHANNEL_COUNT] = {0};
      bool valid = true;
      for (uint8_t i = 0; i < ambit_calibration::CHANNEL_COUNT; ++i){
        char token[25] = {0};
        Serial_Input_Chars(token, ",", 10, sizeof(token) - 1);
        if (!ambit_calibration::parse_adpd_baseline_value(token, &values[i])) valid = false;
      }
      if (!valid || !ambit_calibration::valid_adpd_baseline(values)){
        Serial.println("Baseline rejected");
        break;
      }
      esp_err_t baseline_err = save_adpd_baseline(values);
      if (baseline_err == ESP_OK) Serial.println("Baseline saved and verified");
      else Serial.printf("Baseline save failed: %s\n", esp_err_to_name(baseline_err));
    }
    break;

    case hash("tttt"):
      Serial.println(sizeof(ambit_calibration_info_t));
    break;



    case hash("arrun"):
      console_arrunt("arrun");
      break;

    case hash("arrun1"):
      CONNECTION_TYPE = CONNECTION_TYPES::PLOTTING;
      console_arrunt("arrun1");
      Serial.println("Done");
      break;

    // COMPUTER mode dumps each array after acquisition, avoiding per-point
    // UART gaps while preserving the existing Data/Length text contract.
    case hash("arrun2"):
      CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;
      console_arrunt("arrun2");
      break;

    // arrunt = current CONNECTION_TYPE; arrunt1 = PLOTTING stream; arrunt2 = COMPUTER
    // dump — the same three flavours as arrun / arrun1 / arrun2 (see console_arrunt).
    case hash("arrunt"):
      console_arrunt();
      break;

    case hash("arrunt1"):
      CONNECTION_TYPE = CONNECTION_TYPES::PLOTTING;
      console_arrunt();
      Serial.println("Done");
      break;

    case hash("arrunt2"):
      CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;
      console_arrunt();
      break;

    // Actinic modulation for frequency-response work (PAM.h fmod_*): upload a table of
    // actinic levels, play it on a fixed EXT_SYNC grid, read the raw samples back.
    case hash("fwav"):      // fwav,<total>,<offset>,<hex levels, <= 96 per line>
      console_fwav();
      break;

    case hash("frun"):      // frun,<period_us>[,<slots>][,<wdelay_us>][,<persist>][,<repeats>][,<out>][,<farred>][,<baud>]
      console_frun();
      break;

    case hash("fdump"):     // fdump[,<baud>]: re-print the last frun result block
      console_fdump();
      break;

#ifdef AMBIT_DIAG_TRIGGER
    // Bench diagnostics for plans/DETERMINISTIC_ADPD.md (Phase 0 / gate V0, V1f).
    // Branch-only: compiled out without -DAMBIT_DIAG_TRIGGER (platformio.ini).
    case hash("tseq"):      // tseq,<reps>,<farred>,<integ>[,<frrep>]
    {
      uint16_t reps   = (uint16_t) Serial_Input_Long(",", 10);
      uint8_t  farred = (uint8_t)  Serial_Input_Long(",", 10);
      uint8_t  integ  = (uint8_t)  Serial_Input_Long(",", 10);
      uint8_t  frrep  = (uint8_t)  Serial_Input_Long(",", 10);
      measure_tseq(reps, farred != 0, integ, frrep);
    }
      break;

    case hash("tidle"):     // tidle,<farred>,<integ>,<gate>
    {
      uint8_t farred = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t integ  = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t gate   = (uint8_t) Serial_Input_Long(",", 10);
      measure_idle(farred != 0, integ, gate);
    }
      break;

    case hash("tratio"):    // tratio,<reps>,<N>,<freq>,<integ>
    {
      uint16_t reps  = (uint16_t) Serial_Input_Long(",", 10);
      uint16_t N     = (uint16_t) Serial_Input_Long(",", 10);
      uint16_t freq  = (uint16_t) Serial_Input_Long(",", 10);
      uint8_t  integ = (uint8_t)  Serial_Input_Long(",", 10);
      measure_first_ratio(reps, N, freq, integ);
    }
      break;

    case hash("tstat"):     // pacing stats of the last arrunt (V1j)
      print_trig_stats();
      break;

    case hash("tdrop"):     // tdrop,<n>: lose edge n of the next arrunt (V1g/V1h)
      diag_drop_edge((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("tpark"):     // tpark,<hz>: parked TIMESLOT_PERIOD during arrunt (r_730 noise experiment)
      diag_set_park_hz((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("tslotc"):    // tslotc,<lit>,<width>,<dark2>,<period>: slot-C timing experiment
    {
      uint16_t lit    = (uint16_t) Serial_Input_Long(",", 10);
      uint16_t width  = (uint16_t) Serial_Input_Long(",", 10);
      uint16_t dark2  = (uint16_t) Serial_Input_Long(",", 10);
      uint16_t period = (uint16_t) Serial_Input_Long(",", 10);
      diag_set_slotc_timing(lit ? lit : 72, width ? width : 19, dark2 ? dark2 : 90, period ? period : 58);
    }
      break;

    case hash("twarm"):     // twarm,<ms>: wait before the first edge of each line (Phase 3 1.1)
      diag_set_warm_ms((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("twarmn"):    // twarmn,<n>: warm-up sequences per run (Phase 3 1.1)
      diag_set_warmup_n((uint8_t) Serial_Input_Long(",", 10));
      break;

    case hash("twarmdark"): // twarmdark,<0|1>: warm-up with LEDs dark (Phase 3 1.1 follow-up)
      diag_set_warm_dark((uint8_t) Serial_Input_Long(",", 10));
      break;

    case hash("tarm"):      // tarm,<ms>: arm settle after RUN() (Phase 3 1.3)
      diag_set_arm_ms((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("tseqfr"):    // tseqfr,<frrep>,<start_us>,<step_us>,<reps>: far-red tail sweep (Phase 3 1.2)
    {
      uint8_t  frrep = (uint8_t)  Serial_Input_Long(",", 10);
      uint32_t start = (uint32_t) Serial_Input_Long(",", 10);
      uint32_t step  = (uint32_t) Serial_Input_Long(",", 10);
      uint16_t reps  = (uint16_t) Serial_Input_Long(",", 10);
      measure_farred_tail(frrep, start, step, reps);
    }
      break;

    case hash("tovf"):      // tovf,<n>: overflow the FIFO before sample n of the next arrunt (V2)
      diag_overflow_at((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("tblk"):      // tblk,<N>,<freq>: per-value vs block read comparison (V2)
    {
      uint16_t N    = (uint16_t) Serial_Input_Long(",", 10);
      uint16_t freq = (uint16_t) Serial_Input_Long(",", 10);
      measure_block_read(N, freq);
    }
      break;

    case hash("tinteg"):    // tinteg,<n>: slots A/C integration for both engines
      diag_set_integ((uint8_t) Serial_Input_Long(",", 10));
      break;

    case hash("twfi"):      // twfi,<us>: core idle via WFI through the sequence
      diag_set_wfi_us((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("tsleepq"):   // tsleepq,<us>: light-sleep through the sequence (slot-C noise experiment)
      diag_set_sleepq_us((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("tquiet"):    // tquiet,<us>: SPI-silent wait after the edge (slot-C noise experiment)
      diag_set_quiet_us((uint32_t) Serial_Input_Long(",", 10));
      break;

    case hash("traw"):      // traw,<mode 0 free-run|1 ext-sync>,<N>,<freq>: raw dark/lit dump
    {
      uint8_t  mode = (uint8_t)  Serial_Input_Long(",", 10);
      uint16_t N    = (uint16_t) Serial_Input_Long(",", 10);
      uint16_t freq = (uint16_t) Serial_Input_Long(",", 10);
      measure_raw(mode, N, freq);
    }
      break;

    // Actinic-modulation bench (plans/FREQ_RESPONSE_BENCH.md). Negative or oversized
    // arguments are refused here (clamped so a cast can never wrap into range); the
    // measure_act_* functions check the real ranges. Every call answers, so a host can
    // tell a diag image ("ERROR tamod ...") from a release image ("BAD COMMAND").
    case hash("tamod"):     // tamod,<lo_mA>,<hi_mA>,<half>,<N>,<period_us>,<wdelay_us>
    {
      const long lo     = Serial_Input_Long(",", 10);
      const long hi     = Serial_Input_Long(",", 10);
      const long half   = Serial_Input_Long(",", 10);
      const long n      = Serial_Input_Long(",", 10);
      const long period = Serial_Input_Long(",", 10);
      const long wdelay = Serial_Input_Long(",", 10);
      if (lo < 0 || hi < 0 || half < 0 || n < 0 || period < 0 || wdelay < 0){
        Serial.println("ERROR tamod negative argument");
        Serial.flush();
      }else{
        measure_act_mod((uint16_t)(lo > 65535 ? 65535 : lo), (uint16_t)(hi > 65535 ? 65535 : hi),
                        (uint16_t)(half > 65535 ? 65535 : half), (uint16_t)(n > 65535 ? 65535 : n),
                        (uint32_t) period, (uint32_t) wdelay);
      }
    }
      break;

    case hash("tastep"):    // tastep,<lo_mA>,<hi_mA>,<d_start_us>,<d_step_us>,<n_steps>,<reps>,<rest_ms>
    {
      const long lo      = Serial_Input_Long(",", 10);
      const long hi      = Serial_Input_Long(",", 10);
      const long d_start = Serial_Input_Long(",", 10);
      const long d_step  = Serial_Input_Long(",", 10);
      const long n_steps = Serial_Input_Long(",", 10);
      const long reps    = Serial_Input_Long(",", 10);
      const long rest_ms = Serial_Input_Long(",", 10);
      if (lo < 0 || hi < 0 || n_steps < 0 || reps < 0 || rest_ms < 0 ||
          d_start < -100000 || d_start > 100000 || d_step < -100000 || d_step > 100000){
        Serial.println("ERROR tastep argument out of range");
        Serial.flush();
      }else{
        measure_act_step((uint16_t)(lo > 65535 ? 65535 : lo), (uint16_t)(hi > 65535 ? 65535 : hi),
                         (int32_t) d_start, (int32_t) d_step,
                         (uint16_t)(n_steps > 65535 ? 65535 : n_steps),
                         (uint16_t)(reps > 65535 ? 65535 : reps),
                         (uint16_t)(rest_ms > 65535 ? 65535 : rest_ms));
      }
    }
      break;

    case hash("tasq"):      // tasq,<lo_mA>,<hi_mA>,<half_us>,<cycles>
    {
      const long lo     = Serial_Input_Long(",", 10);
      const long hi     = Serial_Input_Long(",", 10);
      const long half   = Serial_Input_Long(",", 10);
      const long cycles = Serial_Input_Long(",", 10);
      if (lo < 0 || hi < 0 || half < 0 || cycles < 0){
        Serial.println("ERROR tasq negative argument");
        Serial.flush();
      }else{
        measure_act_scope((uint16_t)(lo > 65535 ? 65535 : lo), (uint16_t)(hi > 65535 ? 65535 : hi),
                          (uint32_t) half, (uint32_t) cycles);
      }
    }
      break;
#endif


      case hash("q"):
     {
      uint8_t a = (uint8_t) Serial_Input_Long(",", 10);
      
      uint8_t b = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t c = (uint8_t) Serial_Input_Long(",", 10);
      
      uint8_t arr[24] = {a, 0, 1, 0, 0, b, 0, 1, \
                        a, 0, 1, 0, 0, b, c, 1,\
                        a, 0, 1, 0, 0, b, 0, 1};

      CONNECTION_TYPE = CONNECTION_TYPES::PLOTTING;
      //CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;
      core_run_array(3, arr, 0, false);
      CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;
      
    }                                                                   
      break;

    case hash("get_par"):
    {      
        uint16_t spec[10];        
        Serial.println(get_PAR(spec));
        Serial.printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",spec[0],spec[1],spec[2],spec[3],spec[4],spec[5],spec[6],spec[7],spec[8],spec[9]);      
    }
    break;

    case hash("PAR"):
    {      
        uint16_t spec[10];
        Serial.println(get_PAR(spec) * ambit_calibration_local.spec_coef);
        Serial.printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",spec[0],spec[1],spec[2],spec[3],spec[4],spec[5],spec[6],spec[7],spec[8],spec[9]);      
    }
    break;


        case hash("awake"):
    {

      while(1){
        uint16_t spec[10];        
        get_PAR(spec);
      }
      
    }
    break;


  case hash("r"):
     {
      uint8_t a = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t b = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t c = (uint8_t) Serial_Input_Long(",", 10);
      
      uint8_t arr[24] = {a, 0, 1, 0, 0, b, 0, 1, \
                        a, 0, 1, 0, 0, b, c, 1,\
                        a, 0, 1, 0, 0, b, 0, 1};

      CONNECTION_TYPE = CONNECTION_TYPES::AMBYTE;
      //CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;
      FLAG_DEICE = true;
      core_run_array(3, arr, 0, true);
      FLAG_DEICE = false;
      CONNECTION_TYPE = CONNECTION_TYPES::COMPUTER;
      
    }                                                                   
      break;

      case hash("w"):
     {
      CONNECTION_TYPE = CONNECTION_TYPES::PLOTTING;
      uint16_t length = Serial_Input_Long(",", 10);
      uint8_t interval = (uint8_t) Serial_Input_Long(",", 10);
      uint8_t act = (uint8_t) Serial_Input_Long(",", 10);
      core_run_mpf(length, interval, false, act);      
    }                                                                   
      break;        
      
      
      case hash("a"):
     {
      uint8_t a = Serial_Input_Long(",", 10);
      uint8_t b = Serial_Input_Long(",", 10);

      as7431_blink(a, b);
      
      
    }                                                                   
      break;  

         
      case hash("aa"):
     {
      uint8_t a = Serial_Input_Long(",", 10);
      
      for (uint8_t i = 0; i < 4; i++){
        as7431_blink(i, a);
      }

      for (uint8_t i = 0; i < 4; i++){
        as7431_blink(i, a);
      }

      for (uint8_t i = 0; i < 4; i++){
        as7431_blink(i, a);
      }

      for (uint8_t i = 0; i < 4; i++){
        as7431_blink(i, a);
      }

      
    }                                                                   
      break;  


   


      case hash("set_act"):
      {
        float_t a = (float_t) Serial_Input_Double(",", 10);
        if (ambit_calibration::valid_actinic_coefficient(a)){
          const esp_err_t err = save_actinic_coefficient(a);
          if (err != ESP_OK) Serial.printf("Actinic coefficient save failed: %s\n", esp_err_to_name(err));
        }else{
          Serial.println("Actinic coefficient rejected");
        }
      }                                                                   
      break;

      case hash("set_name"):
      {
        char s[16];

        Serial_Input_Chars(s, ",\n\r", 10, 15);
        preferences.begin("config", false);
        preferences.putString("name", s);
        preferences.end();
      }                                                                  
      break;

      case hash("set_emit"):
      {
        double a = Serial_Input_Double(",", 10);
        preferences.begin("config", false);
        preferences.putDouble("emit", a);
        preferences.end();
      }                                                                   
      break;

      case hash("set_spec"):
      {
          float_t f = (float_t) Serial_Input_Double(",", 10);
          if (ambit_calibration::valid_spec_coefficient(f)){
            const esp_err_t err = save_spec_coefficient(f);
            if (err != ESP_OK) Serial.printf("PAR coefficient save failed: %s\n", esp_err_to_name(err));
          }else{
            Serial.println("PAR coefficient rejected");
          }
      }
      break;

      /* Spectral/PAR calibration — the three-tier chain cmd 35 computes.
       * See plans/AMBIT_COMMAND35_SPECPAR.md.
       *
       * These live on the text console rather than as new binary cmd 17/18
       * subtypes: this is the dialect the Calibratron speaks, and the
       * Calibratron is what runs the calibration. It also reports acceptance,
       * where cmds 17/18 write nothing at all on an unrecognised subtype — no
       * ESP_CMD_DONE, no ESP_CMD_END — so an older image costs the host its full
       * read timeout and, for cmd 18, leaves the unread vector payload behind to
       * desync the next frame.
       *
       * Vectors are ten comma-separated floats in wavelength order:
       * F1..F8, NIR, Clear. Validation and persistence both happen inside the
       * save_* helpers, so every transport shares one predicate. */
      case hash("set_spec_offset"):
      {
        float values[ambit_calibration::SPEC_CHANNEL_COUNT] = {0.0f};
        if (!read_spec_vector(values) || !ambit_calibration::valid_spec_offset(values)){
          Serial.println("Spectral offset rejected");
          break;
        }
        report_spec_save("Spectral offset", save_spec_offset(values));
      }
      break;

      case hash("set_spec_sens"):
      {
        float values[ambit_calibration::SPEC_CHANNEL_COUNT] = {0.0f};
        if (!read_spec_vector(values) || !ambit_calibration::valid_spec_sens(values)){
          Serial.println("Spectral sensitivity rejected");
          break;
        }
        report_spec_save("Spectral sensitivity", save_spec_sens(values));
      }
      break;

      case hash("set_par_weight"):
      {
        float values[ambit_calibration::SPEC_CHANNEL_COUNT] = {0.0f};
        if (!read_spec_vector(values) || !ambit_calibration::valid_par_weight(values)){
          Serial.println("PAR weight rejected");
          break;
        }
        report_spec_save("PAR weight", save_par_weight(values));
      }
      break;

      case hash("set_par_slope"):
      {
        float value = 0.0f;
        char token[25] = {0};
        Serial_Input_Chars(token, ",", 10, sizeof(token) - 1);
        if (!ambit_calibration::parse_calibration_float(token, &value) ||
            !ambit_calibration::valid_par_slope(value)){
          Serial.println("PAR slope rejected");
          break;
        }
        report_spec_save("PAR slope", save_par_slope(value));
      }
      break;

      case hash("set_par_icept"):
      {
        float value = 0.0f;
        char token[25] = {0};
        Serial_Input_Chars(token, ",", 10, sizeof(token) - 1);
        if (!ambit_calibration::parse_calibration_float(token, &value) ||
            !ambit_calibration::valid_par_intercept(value)){
          Serial.println("PAR intercept rejected");
          break;
        }
        report_spec_save("PAR intercept", save_par_intercept(value));
      }
      break;

      /* Text mirror of cmd 33 subtype 4. Onboarding needs to confirm a vector
       * actually landed in NVS, and the Calibratron should not have to speak
       * binary to do it. */
      case hash("get_spec_cal"):
      {
        Serial.print("spec_offset:");
        for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; ++i){
          Serial.printf("%s%.9g", i ? "," : "", ambit_spec_calibration.spec_offset[i]);
        }
        Serial.print("\nspec_sens:");
        for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; ++i){
          Serial.printf("%s%.9g", i ? "," : "", ambit_spec_calibration.spec_sens[i]);
        }
        Serial.print("\npar_weight:");
        for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; ++i){
          Serial.printf("%s%.9g", i ? "," : "", ambit_spec_calibration.par_weight[i]);
        }
        Serial.printf("\npar_slope:%.9g\npar_intercept:%.9g\n",
                      ambit_spec_calibration.par_slope,
                      ambit_spec_calibration.par_intercept);
      }
      break;

      /* AS7341 exposure for cmd 35 and get_spec_raw: set_spec_exp,<gain>,<atime>,<astep>
       * with gain as the as7341_gain_t ordinal, 0 = 0.5x ... 4 = 8x here (the
       * configured bound in calibration_math.h; one-shots still reach 512x).
       * Persisted in NVS. Same three-outcome reply as the calibration setters
       * above, so a host must test for "saved and verified". cmd 31 and PAR /
       * get_par keep the default exposure whatever is set here. */
      case hash("set_spec_exp"):
      {
        ambit_calibration::SpecExposure exposure = ambit_calibration::SPEC_EXPOSURE_DEFAULT;
        if (read_spec_exposure_args(Serial, delimiter, exposure) !=
                ambit_calibration::SPEC_REQUEST_ONE_SHOT ||
            !ambit_calibration::valid_configured_spec_exposure(exposure)){
          Serial.println("Spectral exposure rejected");
          break;
        }
        report_spec_save("Spectral exposure", save_spec_exposure(exposure));
      }
      break;

      // The exposure in effect, which equals NVS until autogain exists. Older
      // images answer BAD COMMAND, which a host reads as the default exposure.
      case hash("get_spec_exp"):
      {
        const ambit_calibration::SpecExposure e = spec_exposure_get();
        Serial.printf("spec_exp:%u,%u,%u\ntint_ms:%.3f\n",
                      (unsigned) e.gain, (unsigned) e.atime, (unsigned) e.astep,
                      (double) ambit_calibration::spec_tint_ms(e.atime, e.astep));
      }
      break;

      /* Text mirror of cmd 35: get_spec_raw[,<gain>,<atime>,<astep>]. Without
       * arguments it reads at the configured exposure; with them it is a
       * one-shot, refused (flags bit 4, configured exposure used) unless all
       * three parse and pass the shared bounds. Labelled lines, matched by
       * label like get_spec_cal; flags and masks are decimal. */
      case hash("get_spec_raw"):
      {
        ambit_calibration::SpecExposure one_shot = ambit_calibration::SPEC_EXPOSURE_DEFAULT;
        const ambit_calibration::SpecRequestKind request =
            read_spec_exposure_args(Serial, delimiter, one_shot);

        core_spectrum_t m;
        core_read_spectrum(&m, request, &one_shot);

        Serial.printf("exposure:%u,%u,%u,%u\n", (unsigned) m.raw.gain_low,
                      (unsigned) m.raw.gain_high, (unsigned) m.raw.atime, (unsigned) m.raw.astep);
        Serial.printf("flags:%u,%u,%u\n", (unsigned) m.flags, (unsigned) m.raw.sat_mask,
                      (unsigned) m.tier.clip_mask);
        Serial.print("raw:");
        for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; ++i){
          Serial.printf("%s%u", i ? "," : "", (unsigned) m.raw.raw[i]);
        }
        Serial.print("\nchan:");
        for (uint8_t i = 0; i < ambit_calibration::SPEC_CHANNEL_COUNT; ++i){
          Serial.printf("%s%.9g", i ? "," : "", (double) m.tier.chan[i]);
        }
        Serial.printf("\npar:%.9g\npar_tier2:%.9g\n", (double) m.tier.par, (double) m.tier.par_tier2);
      }
      break;

       case hash("reboot"):
      {
        ESP.restart();
      }
      break;

      case hash("check"):
      {
        check_connections();
      }
      break;
      
    int optic_test();
      case hash("test"):
      {
        optic_test();
      }
      break;

      int optic_test(uint8_t current, uint8_t num_integ, uint8_t lit_offset, uint8_t dark1_offset, uint8_t dark2_offset, uint8_t pulse_offset, uint8_t pulse_duration);
      
      case hash("test1"):
      {
        uint8_t current = (uint8_t) Serial_Input_Long(",", 10);
        uint8_t num_integ = (uint8_t) Serial_Input_Long(",", 10);
        uint8_t lit_offset = (uint8_t) Serial_Input_Long(",", 10);
        uint8_t dark1_offset = (uint8_t) Serial_Input_Long(",", 10);
        uint8_t dark2_offset = (uint8_t) Serial_Input_Long(",", 10);
        uint8_t pulse_offset = (uint8_t) Serial_Input_Long(",", 10);
        uint8_t pulse_duration = (uint8_t) Serial_Input_Long(",", 10);
        optic_test(current, num_integ, lit_offset, dark1_offset, dark2_offset, pulse_offset, pulse_duration);
      }
      break;
    default:
      Serial.println("BAD COMMAND");
    break;

  }
}
