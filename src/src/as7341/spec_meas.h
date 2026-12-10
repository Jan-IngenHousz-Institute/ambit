#ifndef _SPEC_MEAS_H_
#define _SPEC_MEAS_H_
/* This header went unguarded while it held only macros, externs and prototypes,
 * all of which tolerate repeated inclusion. spec_raw_t does not, and several
 * translation units pull this in twice (directly and via PAM.h). */
#include "Adafruit_AS7341.h"
#include "../pin_config.h"
#include "../../calibration_math.h"

#define PAR_COE1 -0.515
#define PAR_COE2 0.801
#define PAR_COE3 -0.385
#define PAR_COE4 -0.202 
#define PAR_COE5 0.301
#define PAR_COE6 0.183
#define PAR_COE7 0.055
#define PAR_COE8 0.081
#define PAR_COE9 -0.033

#define Spec_COE1 12
#define Spec_COE2 10
#define Spec_COE3 11
#define Spec_COE4 10 
#define Spec_COE5 10
#define Spec_COE6 9
#define Spec_COE7 7
#define Spec_COE8 4
#define Spec_COE9 1

#define PAR_OFFSET 4

/* Exposure. Gain, ATIME and ASTEP are no longer pinned: the constants, the range
 * predicate, the tick and the full-scale and tint arithmetic all live in
 * calibration_math.h (namespace ambit_calibration) so the host tests reach them.
 *
 * Two exposures are in use, and keeping them apart is what leaves every output
 * unchanged by a user's setting:
 *
 *   - SPEC_EXPOSURE_DEFAULT (2x, ATIME 99, ASTEP 499: 139 ms, full scale 50000)
 *     is where the legacy integer weights above were fitted. get_PAR() always
 *     measures there, so cmd 31 and text/JSON PAR / get_par stay byte-identical.
 *     Unscaled counts fit a uint16 at any exposure (the register is 16 bits);
 *     the Spec_COE*-weighted words do not, which is why get_PAR() saturates them.
 *   - The configured exposure, spec_exposure_get(), drives cmd 35 and its
 *     text/JSON mirrors. Tier 1 divides by nominal gain and integration time.
 *     The lamp run measured over 3% PAR bias above 8x. */

/* One spectral read in unscaled counts, plus the settings it was taken under.
 * spec_acquire() programs the chip and fills these from the SAME exposure
 * argument, so the header cannot drift from what was programmed; a failed
 * register write is reported as a fault rather than read back. getGain() and
 * friends would each cost an I2C transaction to return a value we already
 * know, and could not catch a gain step that is merely inaccurate anyway (only
 * an A-B-A comparison at two exposures can). */
typedef struct {
    uint16_t raw[10];     // F1,F2,F3,F4,F5,F6,F7,F8,NIR,Clear — unscaled counts
    uint16_t astep;
    uint8_t  atime;
    /* Gain is per SMUX bank, and which channels belong to which bank is not what
     * the SMUX setup functions are *named*. Both configurations sample Clear and
     * NIR, so the buffer holds two copies of each; SPEC_RAW_INDEX reports slots 8
     * and 9 from spec[11] and spec[10] — the HIGH read. So NIR and Clear divide
     * by gain_high, not gain_low. Latent while both banks run at one gain, a
     * silent data error the moment autoranging makes them differ. */
    uint8_t  gain_low;    // as7341_gain_t ordinal for F1-F4
    uint8_t  gain_high;   // as7341_gain_t ordinal for F5-F8, NIR and Clear
    uint16_t sat_mask;    // bit i = channel i reached digital full scale
    bool     analog_saturated;  // AS7341 ASAT: pegged below digital full scale
    /* An exposure register write or a channel read failed, or data-ready never
     * came: treat the counts as junk. */
    bool     fault;
} spec_raw_t;

extern Adafruit_AS7341 as7341;

extern bool as7341_setup;
bool check_AS7341();
void AS_LED_Current(uint16_t current);
void AS_LED_ON();
void AS_LED_OFF();

void AS_all_channel(uint16_t T1, uint16_t T2, uint16_t *spec);
void AS_all_channel(uint16_t T1, uint16_t T2);
double get_PAR();
double get_PAR(uint16_t *spec);

/* The exposure cmd 35 and its mirrors measure at. RAM only:
 * save_spec_exposure() (nvs1) persists a value and then calls the setter, and
 * an autogain loop can call it directly without wearing flash. Returns false
 * and keeps the current value if valid_configured_spec_exposure() rejects the
 * new one, which includes any gain above 8x. */
ambit_calibration::SpecExposure spec_exposure_get();
bool spec_exposure_set(const ambit_calibration::SpecExposure &exposure);

/* One dual-bank read at `exposure`, in unscaled counts. sat_mask is computed
 * against the 16-bit-capped full scale. Returns false, and sets out->fault, if
 * initialization, a bus transfer or the acquisition deadline failed. A failed
 * read clears all ten counts and both saturation indicators. */
bool spec_acquire(const ambit_calibration::SpecExposure &exposure, spec_raw_t *out);



uint8_t as7431_reg_write(uint8_t reg, uint8_t data);
uint8_t as7431_reg_read(uint8_t reg, uint8_t* data, uint16_t len);
void as7431_blink(uint8_t n, uint8_t intensity);

#endif // _SPEC_MEAS_H_
