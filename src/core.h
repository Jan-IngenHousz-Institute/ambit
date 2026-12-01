#ifndef _CORE_H_
#define _CORE_H_
#include <stdint.h>
#include "calibration_math.h"
#include "src/as7341/spec_meas.h"

/*
 * Transport-agnostic command core (MERGE_PLAN §5).
 *
 * Each function takes already-normalized values (gains 0-indexed, real widths)
 * and operates on the single global config owned by PAM
 * (adpd_current_config / adpd_gains_config / adpd_mode). It does NO wire I/O:
 * no Serial / printf / JSON. The frontends (text do_command, binary run_esp,
 * and later the openJII json adapter) parse their own wire format, resolve
 * their own conventions (sentinels, 1-indexing), call these, then format output.
 *
 * Increment 1 covers the operations whose orchestration was duplicated across
 * the text parser's arrun / arrun1 / arrun2 / q / r / w and set_currents /
 * set_gains cases. The binary frontend adopts the same functions in a later
 * increment, gated on the §13 wire-conformance check.
 */

// Config setters. Values are final/normalized; the caller has already resolved
// its wire conventions. Marks the config dirty (adpd_mode = MPF_MODE) so the
// next array run re-applies it — the text path's "set, then apply on run".
void core_set_currents(uint8_t i620, uint8_t i720, uint8_t ir);
void core_set_gains(uint8_t fluo, uint8_t fluo_ref, uint8_t ir, uint8_t ir_ref,
                    uint8_t sun, uint8_t leaf);

// Apply the current global config to the detector. core_config_detector applies
// unconditionally + enters array mode (binary cmd 10). core_ensure_array_config
// applies only if not already in array mode — for callers (binary cmd 21) that
// interleave wire I/O between the config step and the run step.
void core_config_detector(void);
void core_ensure_array_config(void);

// Array-mode run: the single copy of "ensure config, then run". `persist` is
// treated as a bool (nonzero = LEDs persist), matching the legacy run_arr_type1.
int core_run_array(uint8_t len, uint8_t* arr, uint8_t persist, bool allow_interrupt);

// Multi-phase (trigger-spacer) run; always interruptible (the legacy constant).
int core_run_mpf(uint16_t length, uint8_t interval, bool change_act, uint8_t act);

// Exact-N triggered array run (plans/DETERMINISTIC_ADPD.md): the same line protocol
// and "ensure config, then run" as core_run_array, but the ADPD is edge-driven
// (EXT_SYNC) so exactly N sequences are emitted. Returns 0 or a negative
// ArrTriggerResult (PAM.h); the adapter must reply explicitly on failure because
// logging is compiled out. core_run_array / cmd 21 use this engine as well.
int core_run_array_triggered(uint8_t len, uint8_t* arr, uint8_t persist, bool allow_interrupt,
                             bool json_output = false, bool retain = false);

// ── Spectral reading (cmd 35 and its text/JSON get_spec_raw mirrors) ─────────
// The cmd 35 flags word. Two zones with OPPOSITE polarity, one per byte; the
// full rationale sits with the payload layout in run_esp.cpp case 35.
enum SpecFlag : uint16_t {
    // low byte: conditions, 1 = needs attention
    SPEC_FLAG_SATURATED        = 1U << 0,   // a channel hit digital full scale
    SPEC_FLAG_CLIPPED          = 1U << 1,   // a channel clipped at its dark offset
    SPEC_FLAG_ANALOG_SAT       = 1U << 2,   // AS7341 ASAT (STATUS2)
    SPEC_FLAG_FAULT            = 1U << 3,   // register write, data-ready or read failed
    SPEC_FLAG_ONE_SHOT_REFUSED = 1U << 4,   // asked-for one-shot invalid; configured used
    // high byte: calibration, 1 = confirmed
    SPEC_FLAG_PAR_FIT          = 1U << 8,   // par_weight is an ambit fleet fit
    SPEC_FLAG_TIER3_STORED     = 1U << 9,   // tier-3 slope/intercept stored
};

struct core_spectrum_t {
    spec_raw_t raw;                            // counts + the exposure they were taken at
    ambit_calibration::SpecTierResult tier;    // chan[], par_tier2, par, clip_mask
    uint16_t flags;
};

// One three-tier spectral reading. SPEC_REQUEST_ONE_SHOT measures at *one_shot
// for this reading only (no NVS, configured exposure untouched); CONFIGURED and
// REFUSED measure at spec_exposure_get(), and REFUSED also sets
// SPEC_FLAG_ONE_SHOT_REFUSED so the host can see why the header differs from
// what it asked for. No wire I/O: every transport formats this one struct.
void core_read_spectrum(core_spectrum_t *out,
                        ambit_calibration::SpecRequestKind request =
                            ambit_calibration::SPEC_REQUEST_CONFIGURED,
                        const ambit_calibration::SpecExposure *one_shot = nullptr);

#endif
