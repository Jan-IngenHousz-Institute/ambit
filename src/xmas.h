// Christmas-lights demo image (build env `ambit-xmas`, -DAMBIT_XMAS).
//
// Everything else in the image is the stock firmware: the binary FSM, the text console,
// cmd 33/2 and the OTA receiver all keep working, so an AMBIT running this image can still
// be identified, driven and reflashed by its host. What changes: instead of idling or
// light-sleeping between host bytes, loop() runs the show — the actinic LED (the AS7341
// LED driver, the same LED a protocol line or cmd 5 lights) breathes on a slow sine with a
// period and phase of this board's own, and throws in a random twinkle now and then. A
// host (the xmas Ambyte in Git-repo/ambit-xmas-lights) may add effects on top through
// binary cmd 60 and read the engine's state through cmd 61; both are acked at once and
// the effect itself runs from loop(), so the host never holds the shared bus for it.
//
// Nothing here touches the ADPD, the MLX or the measurement engine. The BOOT-pin reset
// gesture is detached for the whole show (LED current edges spoof it, see
// ambit_boot_gesture_pause()); the shared CHIP_EN line still resets the board.
#pragma once
#include <stdint.h>

// Version of this show image, reported in cmd 33/2 reserved[4] behind the "XMAS" marker so
// the Ambyte can tell an older show image from the one it carries. Bump on every change
// that the Ambyte must push out.
#define AMBIT_XMAS_IMAGE_VER 3

// Start the show: seed from the chip MAC, pick this board's rhythm, light the LED.
// Safe to call once at the end of setup(); a missing AS7341 leaves the engine disabled.
void xmas_begin(void);

// One non-blocking step of the show. Call from loop() whenever no host byte is waiting;
// it writes the LED register only when the level actually changes (<= 50 writes/s).
void xmas_step(void);

// Host effect request (cmd 60: cmd[1] = fx, cmd[2..3] = arg LE). False = unknown fx.
//   0 CANCEL   stop the running effect, back to breathing
//   1 FLASH    arg = delay [10 ms units]; one full-brightness flash after the delay
//              (the Ambyte staggers the delay per channel to make a running light)
//   2 BURST    arg = flashes (0 = 8); quick random sparkles over about two seconds
//   3 SWELL    arg = duration [100 ms units] (0 = 20); ramp to full and back, in sync
//   4 DARK     arg = duration [100 ms units] (0 = 10); go dark, then resume
//   5 MAX_MA   arg = breathing peak [mA] (4..254); 0 = default
//   6 PERIOD   arg = breathing period [100 ms units] (20..300); 0 = pick a new random one
//   7 FLASH_MA arg = flash / twinkle peak [mA] (4..254); 0 = default
//   8 CHIRP    arg = delay [10 ms units]; then a logarithmic chirp of the LED, 0.2 -> 100 Hz
//              in 3 s (sine between dark and the flash peak). Blocking for those 3 s:
//              a 100 Hz sine needs about one LED write per 100 us, which loop() cannot
//              give, so the engine owns the core and the host waits (bytes queue in the
//              UART buffer; the host must not expect an answer before it is over).
bool xmas_fx(uint8_t fx, uint16_t arg);

// Engine state for cmd 61 (little-endian, packed, 16 bytes).
struct __attribute__((packed)) xmas_status_t {
    uint8_t  magic;          // 'X' when the engine runs, 0 when disabled (no AS7341)
    uint8_t  fx;             // effect in progress (see xmas_fx), 0 = breathing/twinkle only
    uint16_t level_ma;       // LED current written last (0 = off)
    uint16_t period_ms;      // current breathing period
    uint8_t  max_ma;         // current breathing peak
    uint8_t  flash_ma;       // current flash / twinkle peak
    uint32_t uptime_s;
    uint16_t twinkles;       // twinkles played since boot
    uint16_t fx_count;       // host effects accepted since boot
};
void xmas_status(xmas_status_t* out);
