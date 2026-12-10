// Christmas-lights demo engine — see xmas.h for the contract.
#include "xmas.h"
#include <Arduino.h>
#include <math.h>
#include "esp_random.h"
#include "esp_system.h"
#include "PAM.h"
#include "esp_timer.h"
#include "src/as7341/spec_meas.h"   // AS_LED_*, check_AS7341, as7341_setup, as7431_reg_*

// ── tunables (override with -D at build time) ───────────────────────────────────────────
// The LED driver reaches 258 mA, a protocol line asks for up to 254 mA, and a measurement
// holds that for a few hundred ms at most. The show runs for hours, four boards on one
// 5 V rail, so breathing peaks well below that and only the flashes go to full.
#ifndef XMAS_BREATHE_MAX_MA
#define XMAS_BREATHE_MAX_MA   100
#endif
#ifndef XMAS_FLASH_MA
#define XMAS_FLASH_MA         200      // the eye barely tells 200 from 254 mA; the rail does
#endif
#ifndef XMAS_PERIOD_MIN_MS
#define XMAS_PERIOD_MIN_MS    5000     // slowest "breath in" + "breath out" is 9 s, fastest 5 s
#endif
#ifndef XMAS_PERIOD_MAX_MS
#define XMAS_PERIOD_MAX_MS    9000
#endif
#ifndef XMAS_TWINKLE_MIN_MS
#define XMAS_TWINKLE_MIN_MS   6000     // a twinkle every 6..18 s, at random
#endif
#ifndef XMAS_TWINKLE_MAX_MS
#define XMAS_TWINKLE_MAX_MS   18000
#endif
#ifndef XMAS_RETUNE_MIN_MS
#define XMAS_RETUNE_MIN_MS    120000   // pick a new breathing period every 2..4 min
#endif
#ifndef XMAS_RETUNE_MAX_MS
#define XMAS_RETUNE_MAX_MS    240000
#endif
static constexpr uint32_t kStepMs     = 20;    // 50 Hz evaluation; the register is written on change only
static constexpr uint32_t kFlashOnMs  = 60;    // twinkle flash
static constexpr uint32_t kFlashOffMs = 70;    // dark gap between twinkle flashes
static constexpr uint32_t kFxFlashMs  = 150;   // host FLASH (fx 1)
// fx 8: logarithmic chirp. Perceptually a slow pulse that accelerates into a flicker and
// ends as a steady glow (100 Hz is past flicker fusion). ~48 cycles in 3 s.
static constexpr float    kChirpF0    = 0.2f;
static constexpr float    kChirpF1    = 100.0f;
static constexpr float    kChirpT     = 3.0f;

// ── state ───────────────────────────────────────────────────────────────────────────────
static bool     g_enabled   = false;
static uint32_t g_t0        = 0;        // show start, millis()
static uint32_t g_last_step = 0;
static uint16_t g_level     = 0xFFFF;   // last level written (0xFFFF = never)
static bool     g_led_on    = false;    // LED_ACT as we left it

static uint32_t g_period_ms = 7000;
static float    g_phase     = 0;        // running breathing phase [rad]; starts from the MAC so boards booted together differ
static uint32_t g_phase_t   = 0;        // when g_phase was last advanced
static uint8_t  g_max_ma    = XMAS_BREATHE_MAX_MA;
static uint8_t  g_flash_ma  = XMAS_FLASH_MA;
static uint32_t g_retune_at = 0;

// twinkle: a short train of flashes
static uint32_t g_twinkle_at = 0;
static uint8_t  g_tw_left    = 0;       // flashes still to play
static uint32_t g_tw_edge    = 0;       // next on/off edge
static bool     g_tw_on      = false;

// host effect
static uint8_t  g_fx        = 0;
static uint32_t g_fx_t0     = 0;        // when the effect was accepted
static uint32_t g_fx_start  = 0;        // when it begins (FLASH delay)
static uint32_t g_fx_len    = 0;        // its duration once begun
static uint16_t g_fx_arg    = 0;
static uint32_t g_fx_edge   = 0;        // BURST: next sparkle edge
static bool     g_fx_on     = false;

static uint16_t g_twinkles  = 0;
static uint16_t g_fx_count  = 0;

static inline uint32_t rnd(uint32_t lo, uint32_t hi){          // uniform in [lo, hi]
    return lo + (esp_random() % (hi - lo + 1));
}

// ── LED writes ──────────────────────────────────────────────────────────────────────────
// AS_LED_Current() is the Adafruit path (bank select + register, ~0.5 ms): a handful of
// I2C transfers per level change is nothing at this rate, and unlike the measurement
// engine's bank-held fast path it leaves the AS7341 usable by any host command in between.
// Levels are 2 mA steps; 0..3 is off. Only a change reaches the bus.
static void set_ma(uint16_t ma){
    if (ma > 254) ma = 254;
    if (ma < 4) ma = 0;
    ma &= ~1u;
    if (ma == g_level) return;
    if (ma == 0){
        AS_LED_OFF();
        g_led_on = false;
    }else{
        AS_LED_Current(ma);              // current first, then enable: no flash at a stale level
        if (!g_led_on){ AS_LED_ON(); g_led_on = true; }
    }
    g_level = ma;
}

// Breathing level: raised cosine of a running phase, squared. The phase advances by the time
// elapsed at the current period, so a new period (retune, fx 6) bends the curve instead of
// jumping it. The square spends more of each period near dark, where the eye (and the LED's
// 2 mA steps) need the finer resolution, and makes the swell look like breathing instead of
// a triangle.
static void advance_phase(uint32_t now){
    g_phase += 2.0f * (float)M_PI * (float)(now - g_phase_t) / (float) g_period_ms;
    if (g_phase > 2.0f * (float)M_PI) g_phase -= 2.0f * (float)M_PI;
    g_phase_t = now;
}
static uint16_t breathe_ma(void){
    const float x = 0.5f - 0.5f * cosf(g_phase);
    return (uint16_t) lroundf((float) g_max_ma * x * x);
}

static void retune(bool new_phase){
    g_period_ms = rnd(XMAS_PERIOD_MIN_MS, XMAS_PERIOD_MAX_MS);
    if (new_phase) g_phase = (float) rnd(0, 6283) / 1000.0f;
    g_retune_at = millis() + rnd(XMAS_RETUNE_MIN_MS, XMAS_RETUNE_MAX_MS);
}

// ── chirp (fx 8) ────────────────────────────────────────────────────────────────────────
// The Adafruit path costs ~0.5 ms per level (bank select each time); at 100 Hz that is a
// 20-step sine at best. Holding REG_BANK=1 makes a level one 70 us write of the LED
// register (the measurement engine's fast path does the same, PAM.cpp act_fast_*). CFG0 is
// restored and the LED left off afterwards, so the next set_ma() goes through the normal
// path again from a known state.
static inline uint8_t led_byte(uint16_t ma){
    if (ma < 4) return 0;
    if (ma > 254) ma = 254;
    return (uint8_t)(0x80 | ((ma - 4) / 2));
}

static void chirp_blocking(void){
    uint8_t cfg0 = 0, config = 0;
    as7431_reg_read(0xA9, &cfg0, 1);
    cfg0 &= (uint8_t) ~0x10;
    as7431_reg_write(0xA9, (uint8_t)(cfg0 | 0x10));            // bank 1: 0x70 / 0x74 reachable
    as7431_reg_read(0x70, &config, 1);
    as7431_reg_write(0x70, (uint8_t)(config | 0x08));          // LED_SEL
    const float lnr = logf(kChirpF1 / kChirpF0);
    const float k   = 2.0f * (float)M_PI * kChirpF0 * kChirpT / lnr;
    const int64_t t0 = esp_timer_get_time();
    uint8_t last = 0xFF;
    for (;;){
        const float t = (float)(esp_timer_get_time() - t0) * 1e-6f;
        if (t >= kChirpT) break;
        const float ph = k * (expf(lnr * t / kChirpT) - 1.0f);  // phase of an exponential sweep
        const float x  = 0.5f - 0.5f * cosf(ph);
        const uint8_t b = led_byte((uint16_t) lroundf((float) g_flash_ma * x));
        if (b != last){ as7431_reg_write(0x74, b); last = b; }
    }
    as7431_reg_write(0x74, 0);
    as7431_reg_write(0xA9, cfg0);                               // bank 0 again
    g_level = 0;                                                // off, and the Adafruit view agrees
    g_led_on = false;
}

// ── public ──────────────────────────────────────────────────────────────────────────────
void xmas_begin(void){
    if (!as7341_setup) check_AS7341();
    g_enabled = as7341_setup;
    if (!g_enabled) return;
    // Seed the phase from the MAC as well as the RNG: four boards powered from one rail
    // boot within the same millisecond, and the RNG alone is not obviously independent then.
    const uint64_t mac = ESP.getEfuseMac();
    g_phase = (float)((mac ^ (mac >> 24)) % 6283u) / 1000.0f;
    retune(false);
    ambit_boot_gesture_pause();      // LED edges land in the gesture's 8-12 ms window
    g_t0 = millis();
    g_phase_t = g_t0;
    g_twinkle_at = g_t0 + rnd(2000, XMAS_TWINKLE_MAX_MS);
    g_last_step = 0;
    set_ma(breathe_ma());
}

bool xmas_fx(uint8_t fx, uint16_t arg){
    if (!g_enabled && fx != 0) return false;
    const uint32_t now = millis();
    switch (fx){
    case 0:
        g_fx = 0;
        return true;
    case 1:  // FLASH after delay
        g_fx = 1; g_fx_t0 = now; g_fx_start = now + (uint32_t) arg * 10; g_fx_len = kFxFlashMs;
        break;
    case 2:  // BURST
        g_fx = 2; g_fx_t0 = now; g_fx_start = now; g_fx_arg = arg ? arg : 8;
        g_fx_len = 2000; g_fx_edge = now; g_fx_on = false;
        break;
    case 3:  // SWELL
        g_fx = 3; g_fx_t0 = now; g_fx_start = now; g_fx_len = (uint32_t)(arg ? arg : 20) * 100;
        break;
    case 4:  // DARK
        g_fx = 4; g_fx_t0 = now; g_fx_start = now; g_fx_len = (uint32_t)(arg ? arg : 10) * 100;
        break;
    case 5:  // breathing peak
        g_max_ma = (arg >= 4 && arg <= 254) ? (uint8_t) arg : (uint8_t) XMAS_BREATHE_MAX_MA;
        g_fx_count++;
        return true;
    case 6:  // breathing period
        if (arg >= 20 && arg <= 300) { g_period_ms = (uint32_t) arg * 100; g_retune_at = now + rnd(XMAS_RETUNE_MIN_MS, XMAS_RETUNE_MAX_MS); }
        else retune(false);
        g_fx_count++;
        return true;
    case 8:  // CHIRP after delay
        g_fx = 8; g_fx_t0 = now; g_fx_start = now + (uint32_t) arg * 10; g_fx_len = (uint32_t)(kChirpT * 1000);
        break;
    case 7:  // flash / twinkle peak
        g_flash_ma = (arg >= 4 && arg <= 254) ? (uint8_t) arg : (uint8_t) XMAS_FLASH_MA;
        g_fx_count++;
        return true;
    default:
        return false;
    }
    g_tw_left = 0;                   // an effect pre-empts a twinkle in progress
    g_fx_count++;
    return true;
}

void xmas_step(void){
    if (!g_enabled) return;
    const uint32_t now = millis();
    if (now - g_last_step < kStepMs) return;
    g_last_step = now;
    if ((int32_t)(now - g_retune_at) >= 0) retune(false);
    advance_phase(now);

    uint16_t level = breathe_ma();

    // host effect first: it owns the LED while it lasts
    if (g_fx){
        if (now < g_fx_start){
            // waiting for a staggered FLASH: keep breathing
        }else if (now - g_fx_start >= g_fx_len){
            g_fx = 0;                                        // done; breathing resumes below
        }else{
            const uint32_t e = now - g_fx_start;             // elapsed inside the effect
            switch (g_fx){
            case 1: level = g_flash_ma; break;
            case 2: {                                        // sparkles: random on/off edges
                if ((int32_t)(now - g_fx_edge) >= 0){
                    g_fx_on = !g_fx_on;
                    g_fx_edge = now + (g_fx_on ? rnd(30, 60) : rnd(40, (uint32_t)(2000 / g_fx_arg) + 40));
                }
                level = g_fx_on ? g_flash_ma : 0;
                break; }
            case 3: {                                        // swell: raised cosine to full and back
                const float x = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * (float) e / (float) g_fx_len);
                level = (uint16_t) lroundf((float) g_flash_ma * x);
                if (level < breathe_ma()) level = breathe_ma();
                break; }
            case 4: level = 0; break;                        // dark
            case 8:                                          // chirp: owns the core for 3 s
                chirp_blocking();
                g_fx = 0;
                g_last_step = millis();
                return;
            default: g_fx = 0; break;
            }
            set_ma(level);
            return;
        }
    }

    // twinkle: a train of 2..4 short full flashes with dark gaps
    if (g_tw_left == 0 && (int32_t)(now - g_twinkle_at) >= 0){
        g_tw_left = (uint8_t) rnd(2, 4);
        g_tw_on = true;
        g_tw_edge = now + kFlashOnMs;
        g_twinkles++;
        g_twinkle_at = now + rnd(XMAS_TWINKLE_MIN_MS, XMAS_TWINKLE_MAX_MS);
    }
    if (g_tw_left){
        if ((int32_t)(now - g_tw_edge) >= 0){
            if (g_tw_on){ g_tw_on = false; g_tw_edge = now + kFlashOffMs; }
            else { g_tw_left--; if (g_tw_left){ g_tw_on = true; g_tw_edge = now + kFlashOnMs; } }
        }
        if (g_tw_left) level = g_tw_on ? g_flash_ma : 0;
    }

    set_ma(level);
}

void xmas_status(xmas_status_t* out){
    *out = xmas_status_t();
    out->magic     = g_enabled ? 'X' : 0;
    out->fx        = g_fx;
    out->level_ma  = (g_level == 0xFFFF) ? 0 : g_level;
    out->period_ms = (uint16_t) g_period_ms;
    out->max_ma    = g_max_ma;
    out->flash_ma  = g_flash_ma;
    out->uptime_s  = (millis() - g_t0) / 1000;
    out->twinkles  = g_twinkles;
    out->fx_count  = g_fx_count;
}
