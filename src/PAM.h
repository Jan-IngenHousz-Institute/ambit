#ifndef _PAM_H_
#define _PAM_H_
#include "src/adpd/u_adpd6100.h"
#include "src/as7341/spec_meas.h"
#include "src/devices_init.h"
#include "src/mlx90632/u_mlx.h"
#include "data_utils.h"
#include <Arduino.h>


extern ADPD6 adpd;
extern uint8_t adpd_mode;

typedef struct{
    bool init = false;
    uint8_t I620 = 110;
    uint8_t I720 = 40;
    uint8_t IR = 20;
} adpd_current_config_t;

typedef struct {
    bool init = false;
    uint8_t Fluo = 1;
    uint8_t FluoRef = 5;
    uint8_t IR = 5;
    uint8_t IRRef = 1;
    uint8_t Sun = 5;
    uint8_t Leaf = 5;
} adpd_gains_config_t;


extern adpd_current_config_t adpd_current_config;
extern adpd_gains_config_t adpd_gains_config;



int conf_slow_FR_1(uint8_t I620, uint8_t I730, uint8_t I_FR, uint8_t G_Fluor, uint8_t G_FluorRef, uint8_t G_Sun, uint8_t G_IR, uint8_t G_FR, uint8_t G_FRref);
int conf_slow_FR_1(void);
int fluor_offset_test(uint8_t current, uint8_t num_integ, uint8_t lit_offset, uint8_t dark1_offset, uint8_t dark2_offset, uint8_t pulse_offset, uint8_t pulse_duration);

int MPF(uint16_t mode, uint16_t current, uint16_t dc_current, uint8_t sign_gain, uint8_t ref_gain);
int MPF(uint16_t mode, uint16_t dc_current);
int run_arr_type1(uint8_t length, uint8_t* arr, bool led_persist);
// retain=true: keep all result buffers (including the v3 env-offset array) alive
// in the async holder so a later FETCH can stream them. Default false preserves
// the legacy synchronous send+free lifecycle.
int run_arr_type1(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt, bool json_output = false, bool retain = false);
// Bench-only reference; normal run_arr_type1 now delegates to EXT_SYNC.
int run_arr_type1_freerun(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt,
                         bool json_output = false, bool retain = false);
int run_trigger_spacer(uint16_t length, uint8_t interval, bool change_act, uint8_t act, bool interrrupt);

// ── Exact-N triggered acquisition (plans/DETERMINISTIC_ADPD.md) ──────────────
// Deterministic sibling of run_arr_type1: same frozen 8-byte line protocol, same
// calibration / storage / sinks (shared helpers), but the ADPD runs in EXT_SYNC so
// every sample is one GPIO10 edge -> exactly one timeslot sequence. Emitted LED
// sequences == edges == stored == num_ptx at every rate. `freq` is the software
// pacing target (period 1/freq), not a free-run divider. arrun / cmd 21 / cmd 22
// now use this engine too. Binary array 9 carries actual ESP edge times; paired
// gateway support is required to preserve the v3 time axis after the default swap.
// Returns ARR_TRIG_OK or a negative ArrTriggerResult. Logging is compiled out
// (-DCORE_DEBUG_LEVEL=0), so every adapter must reply explicitly on failure.
enum ArrTriggerResult {
    ARR_TRIG_OK           =  0,
    ARR_TRIG_ABORT        = -1,   // generic / internal
    ARR_TRIG_BAD_LINE     = -2,   // total N outside 1..MAX_DATACLASS_SIZE-1, or freq == 0
    ARR_TRIG_NOMEM        = -3,   // dataclass allocation failed
    ARR_TRIG_LOST_TRIGGER = -4,   // an edge produced no full readout within the per-sample bound
    ARR_TRIG_FIFO_DESYNC  = -5,   // FIFO held more than the one sequence the edge asked for (or overflowed)
    ARR_TRIG_IO_ERROR     = -6,   // SPI/driver error on FIFO_BYTE_COUNT or the FIFO read
    ARR_TRIG_PLOT_RATE    = -7,   // PLOTTING sink (arrunt1) asked above kTrigPlotMaxHz
    ARR_TRIG_RATE_LIMIT   = -8,   // freq above kTrigMaxHz: refused rather than silently run at the ceiling
};
int run_arr_trigger_validate(uint8_t length, uint8_t* arr);
// Owned by ambit-1.ino (the ISR lives there): the BOOT-pin reset gesture is paused for
// the duration of a triggered run, see the definition for why.
void ambit_boot_gesture_pause(void);
void ambit_boot_gesture_resume(void);
int run_arr_trigger(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt,
                    bool json_output = false, bool retain = false);

// ── Actinic modulation: frequency response of fluorescence (plans/FREQ_RESPONSE_BENCH.md) ──
// The host uploads a table of actinic levels (protocol mA: 0..3 off, 4..255 in 2 mA steps),
// one per sample; fmod_run() plays it on a fixed EXT_SYNC grid and keeps the raw readouts.
// The table IS the carrier: sample k is acquired with the actinic at table[k], because a level
// only changes between sequences (one AS7341 register write after the read-out, finished
// before the next edge). Square, sine, multisine, chirp are all just tables on the host.
// Transport-agnostic: no wire I/O here (except draining an abort byte); adapters print, and a
// streaming adapter does it through the fmod_sink_t it hands in.
// REPEAT. A run plays the table `repeats` times (0 = until the host aborts). The index wraps and
// the fixed grid carries on: sample k is planned at k·period and held at table[k mod n]; the
// write from the last level to the first is like any other. Samples are counted in 32 bits.
// OUTPUT. STORE keeps every sample in RAM (n·repeats ≤ FMOD_MAX_SAMPLES, printed after the run);
// STREAM hands each sample to the sink as it is acquired (no length limit, the period must leave
// room for the sink's line); AVERAGE keeps one 64-bit sum per table position and raw word over
// all repeats (periodic signals too fast to stream).
// FAR-RED. Optional treatment slots ts3..ts8 at the far-red current of set_currents (third
// value), as arrun's far-red lines. Needs slots 3. The pulses per slot are the most that fit the
// period; the actinic write waits for the end of the train, so it never lands inside it.
#define FMOD_MAX_SAMPLES (MAX_DATACLASS_SIZE - 1)   // table length; also the STORE limit on n·repeats
enum FmodResult {
    FMOD_OK       =   0,
    FMOD_BAD_ARG  = -20,   // period / slots / write delay / options out of range (period below the
                           // floor of the chosen options), or a non-sequential upload
    FMOD_NO_TABLE = -21,   // no complete table uploaded
    FMOD_NOMEM    = -22,   // table or result buffers could not be allocated
    FMOD_AS7341   = -23,   // AS7341 not reachable: no actinic
    FMOD_ABORTED  = -24,   // the host sent a byte during the run; the samples so far are kept
};                         // ADPD failures reuse ArrTriggerResult (-4 lost edge, -5 desync, -6 SPI)
enum FmodOut : uint8_t {
    FMOD_OUT_STORE   = 0,  // every sample kept in RAM, printed after the run (the original mode)
    FMOD_OUT_STREAM  = 1,  // every sample handed to the sink as it is acquired
    FMOD_OUT_AVERAGE = 2,  // one accumulated value per table position over all repeats
};
struct fmod_params_t {
    uint32_t period_us = 0;
    uint8_t  slots = 2;
    uint32_t wdelay_us = 0;
    bool     persist = false;
    uint32_t repeats = 1;        // table repeats; 0 = until the host aborts (STREAM / AVERAGE only)
    uint8_t  out = FMOD_OUT_STORE;
    bool     farred = false;     // far-red treatment slots on during the run (needs slots 3)
    uint32_t sink_us = 0;        // STREAM: longest time the sink may take per sample (its worst line)
};
// STREAM sink. begin() runs once after the arguments are accepted and before any light is
// switched on (fmod_info() already holds the run's parameters, far-red repeats and floor); from
// then on the adapter owes the host a complete reply whatever rc turns out to be. begin()
// returning false (the adapter lost its host, e.g. a baud handshake went unanswered) ends the run
// with FMOD_ABORTED before any light, and the adapter owes nothing more. sample() runs right after
// sample k's level write, with that write's completion in w_us. It must have finished all of its
// I/O when it returns — the core may light-sleep next and a sleeping UART loses bytes.
struct fmod_sink_t {
    bool (*begin)(void* ctx);
    void (*sample)(void* ctx, uint32_t k, uint16_t act_ma, int32_t late_us, int32_t w_us,
                   const uint32_t* raw, uint8_t values);
    void* ctx;
};
struct fmod_info_t {
    int      rc = 0;
    uint16_t n = 0;              // table length
    uint32_t got = 0;            // samples acquired (stored, streamed or accumulated)
    uint8_t  slots = 2;          // 2: sun,leaf,s_dark,s_lit,r_dark,r_lit   3: + s730,r730
    uint8_t  values = 6;         // raw words per sample
    uint8_t  quiet = 0;          // TrigQuietMode used (0 busy, 1 wfi, 2 light sleep; a stream: the
                                 // quietest whose floor the period meets)
    uint32_t period_us = 0;
    uint32_t wdelay_us = 0;      // earliest write time after an edge (0 = right after the read-out)
    uint32_t writes = 0, write_errors = 0, write_min_us = 0, write_max_us = 0;
    uint32_t guard_late = 0;     // writes that finished inside the guard before the next edge
    uint32_t max_late_us = 0;    // worst edge offset from its planned slot
    uint32_t table_crc = 0;      // CRC-32 (zlib) of the table that was played
    uint8_t  persist = 0;        // 1: the actinic was left at the last level after a clean run
    uint16_t led_end_ma = 0;     // LED register read back at the end of the run (before switching off)
    // Options added with repeat / stream / far-red / average. A run with repeats 1, out STORE and
    // far-red off is the original frun and its adapter reply must not change (fmod_extended()).
    uint32_t repeats = 1;        // as requested; 0 = until the host aborts
    uint32_t total = 0;          // samples planned: n·repeats, 0 = open-ended
    uint8_t  out = FMOD_OUT_STORE;
    uint8_t  farred = 0;         // 1: far-red treatment slots ran
    uint8_t  fr_reps = 0;        // far-red pulses per treatment slot (ts3..ts8)
    uint32_t fr_train_us = 0;    // nominal whole sequence ts0..ts8 (bench model, no unit margin)
    float    fr_on = 0;          // fraction of the period the far-red LED is lit: 6·reps·200 µs / period
    uint32_t floor_us = 0;       // shortest period these options accept
    uint32_t sink_us = 0;        // STREAM: per-sample sink budget the floor includes
    uint32_t sink_max_us = 0;    // STREAM: longest sink call measured
    uint32_t rows = 0;           // rows the adapter can print again: STORE got, AVERAGE n, STREAM 0
};
inline bool fmod_extended(const fmod_info_t& f){
    return f.repeats != 1 || f.out != FMOD_OUT_STORE || f.farred != 0;
}
// Upload: offset 0 starts a new table of `total` levels (total 0 frees table and results);
// later chunks must continue exactly where the previous one ended. Returns FmodResult.
int fmod_table_put(uint16_t total, uint16_t offset, const uint8_t* levels, uint16_t count);
uint16_t fmod_table_total(void);
uint16_t fmod_table_filled(void);
uint32_t fmod_table_crc(void);
// Play the uploaded table: period_us per sample (750 µs .. 60 s, and at least the floor of the
// chosen options), slots 2 or 3, writes not before wdelay_us after an edge. Blocks until done.
// LED off at the end unless `persist` (clean runs only: the leaf stays at the table's last
// level for the next run of a sweep). `sink` is required for STREAM. Returns FmodResult.
int fmod_run(const fmod_params_t& p, bool allow_interrupt, const fmod_sink_t* sink = NULL);
// The original call: one pass of the table, every sample stored.
int fmod_run(uint32_t period_us, uint8_t slots, uint32_t wdelay_us, bool persist, bool allow_interrupt);
const fmod_info_t& fmod_info(void);
// STORE row k of the last run: actual actinic mA held during it, edge offset from its slot,
// completion of the write issued after it (µs after its edge, -1 none), raw words.
bool fmod_sample(uint32_t k, uint16_t* act_ma, int32_t* late_us, int32_t* w_us, const uint32_t** raw);
// AVERAGE row `pos` of the last run: actinic mA at that table position, how many samples were
// accumulated there (got/n, +1 for the positions an aborted repeat reached), and the per-word sums.
bool fmod_average(uint16_t pos, uint16_t* act_ma, uint32_t* count, const uint64_t** sums);

#ifdef AMBIT_DIAG_TRIGGER
// Bench diagnostics (plan §6 Phase 0, gates V0/V1f). Console-only, branch-only:
// they print on UART0 and are compiled out without -DAMBIT_DIAG_TRIGGER.
// tseq,<reps>,<farred>,<integ>[,<frrep>]: edge -> full-FIFO time, min/mean/max.
int measure_tseq(uint16_t reps, bool farred, uint8_t integ, uint8_t frrep);
// tidle,<farred>,<integ>,<gate>: arm EXT_SYNC, send NO edges for 2 s, count bytes.
int measure_idle(bool farred, uint8_t integ, uint8_t gate);
// tratio,<reps>,<N>,<freq>,<integ>: first-sample s/r vs steady state (plan §4.6).
int measure_first_ratio(uint16_t reps, uint16_t N, uint16_t freq, uint8_t integ);
// tstat: pacing statistics of the last run_arr_trigger() (gate V1j).
void print_trig_stats(void);
// tdrop,<n>: skip the n-th edge of the next run_arr_trigger() (gates V1g/V1h). 0 disarms.
void diag_drop_edge(uint32_t n);
// tpark,<hz>: parked internal period used while EXT_SYNC drives the chip (default 10).
void diag_set_park_hz(uint32_t hz);
// tquiet,<us>: SPI-silent wait after each edge before the first FIFO poll (0 = off).
void diag_set_quiet_us(uint32_t us);
// tsleepq,<us>: light-sleep the core for <us> after each edge (0 = off).
void diag_set_sleepq_us(uint32_t us);
// twfi,<us>: block on a one-shot timer (idle task / WFI) for <us> after each edge (0 = off).
void diag_set_wfi_us(uint32_t us);
// tslotc,<lit>,<width>,<dark2>,<period>: re-time slot C for both engines (production 72,19,90,58).
void diag_set_slotc_timing(uint16_t lit, uint16_t width, uint16_t dark2, uint16_t period);
// tinteg,<n>: NUM_INT of slots A and C for both engines (production 4).
void diag_set_integ(uint8_t n);
// tovf,<n>: before sample n of the next run_arr_trigger(), fire 31 extra edges unread so
// the 640-byte FIFO overflows — the run must abort with -5, never hang (gate V2).
void diag_overflow_at(uint32_t n);
// tblk,<N>,<freq>: N EXT_SYNC sequences, alternating per-value readfifo() and
// readfifo_block(); reports per-column stats for both and the leftover-byte count (gate V2).
int measure_block_read(uint16_t N, uint16_t freq);
// Phase 3 (plans/PHASE3_HANDOFF.md): twarm,<ms> pre-first-edge wait; tarm,<ms> arm settle;
// tseqfr,<frrep>,<start_us>,<step_us>,<reps> far-red tail boundary sweep.
void diag_set_warm_ms(uint32_t ms);
void diag_set_arm_ms(uint32_t ms);
void diag_set_warmup_n(uint8_t n);   // twarmn,<n>: warm-up sequences per run (production 3)
void diag_set_warm_dark(uint8_t on);  // twarmdark,<0|1>: warm-up sequences with the LED drivers at zero current
int measure_farred_tail(uint8_t frrep, uint32_t start_us, uint32_t step_us, uint16_t reps);
// traw,<mode>,<N>,<freq>: dump N raw readouts (sun, leaf, s_dark, s_lit, r_dark, r_lit,
// s730, r730) as CSV; mode 0 = free-run at freq, 1 = EXT_SYNC paced at freq. For the
// "why is s_630 9 % higher in EXT_SYNC" question: which raw term moves.
int measure_raw(uint8_t mode, uint16_t N, uint16_t freq);
// Actinic-modulation bench (plans/FREQ_RESPONSE_BENCH.md): levels in protocol mA.
// tamod,<lo>,<hi>,<half>,<N>,<period_us>,<wdelay_us>: N samples, static (half 0) or square.
int measure_act_mod(uint16_t lo, uint16_t hi, uint16_t half, uint16_t N, uint32_t period_us, uint32_t wdelay_us);
// tastep,<lo>,<hi>,<d_start_us>,<d_step_us>,<n_steps>,<reps>,<rest_ms>: equivalent-time
// step response + write keep-out window (edge − write completion swept through d).
int measure_act_step(uint16_t lo, uint16_t hi, int32_t d_start, int32_t d_step,
                     uint16_t n_steps, uint16_t reps, uint16_t rest_ms);
// tasq,<lo>,<hi>,<half_us>,<cycles>: bare lo<->hi toggle for a scope, ADPD stopped.
int measure_act_scope(uint16_t lo, uint16_t hi, uint32_t half_us, uint32_t cycles);
#endif

// ── Async (trigger/poll/fetch) result holder — parallel measurement protocol ──
// A run started via ambit_async_run_start() blocks the C3 to completion (as the
// synchronous run does today) but RETAINS its result arrays instead of streaming
// them, so the host can trigger all sensors, then poll state and fetch later.
enum { AMBIT_ASYNC_IDLE = 0, AMBIT_ASYNC_DONE = 1, AMBIT_ASYNC_ERROR = 2 };
int     ambit_async_run_start(uint8_t length, uint8_t* arr, bool led_persist, bool allow_interrupt);
uint8_t ambit_async_get_state(void);   // AMBIT_ASYNC_IDLE | DONE | ERROR
int     ambit_async_fetch(void);       // stream retained arrays (AMBYTE FSM), then clear; 0 ok
void    ambit_async_clear(void);       // free any retained buffers, state -> IDLE
uint32_t PAM_get_env(uint8_t mode, unsigned int t0);
uint32_t PAM_retrieve_env(uint32_t r, uint8_t* mode, float_t* data_f = NULL, int16_t* data_i = NULL);
enum FluorOffsetResult {
    FLUOR_OFFSET_OK = 0,
    FLUOR_OFFSET_INVALID_ARGUMENT = -1,
    FLUOR_OFFSET_CONFIG_ERROR = -2,
    FLUOR_OFFSET_ADPD_ERROR = -3,
    FLUOR_OFFSET_TIMEOUT = -4,
};
int fluor_offset(uint32_t* ret);
enum ADPD_CONFIG_MODE {
    MPF_MODE,
    IDLE,
    ARRAY_MODE1,
    ARRAY_SLOW,
    FUTURE
};

#endif
