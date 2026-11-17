# Branch plan: `feat/fluo-freq-response` — actinic modulation for fluorescence frequency response

> Status (2026-11-17): **implemented and hardware-tested** on AmbitV003 against a fluorescent
> reference paper (office, low ambient). Bench checks B1–B4 run with the diag verbs; the shipped
> verbs `fwav` / `frun` / `fdump` pass a 34-point acceptance test on the release image; the
> notebook `notebooks/fluo_freq_response.ipynb` (square, sine, multisine, chirps, stepped sweep;
> helpers in `notebooks/helper_ambit_frequency.py`, incl. `sine_plan()` for the sine limits)
> executes end to end on the device. Binary (Ambyte) path and router untouched.

## 1. What the branch does

The host uploads a **table of actinic levels, one per sample** (protocol mA: 0–3 off, 4–255 in
2 mA steps; 255 → 254 mA), and the AMBIT plays it on a fixed EXT_SYNC grid while measuring.
**The table is the carrier**: sample *k* is acquired with the actinic held at `table[k]`, because
the level only changes between ADPD sequences — one AS7341 register write (fast path from
`feat/chop-gaps`: REG_BANK held, one write of 0x74) after the read-out, done ≥ 100 µs before the
next edge. Square, sine, multisine, chirp are host-side tables. Raw per-sample data comes back.

| Verb | Arguments | Reply |
|---|---|---|
| `fwav` | `total, offset, hex` (≤ 96 levels per line, sequential; offset 0 starts a table, `fwav,0,0` frees it) | `fwav: total= filled= crc=` (zlib CRC-32 of the table so far) or `ERROR fwav <rc> …` |
| `frun` | `period_us [, slots 2\|3] [, wdelay_us] [, persist 0\|1]` | `frun: n got period_us slots wdelay_us persist quiet rc crc led_end_mA`, `frun_writes: writes errors write_min_us write_max_us guard_late max_late_us`, CSV `idx,act_mA,late_us,w_us,sun,leaf,s_dark,s_lit,r_dark,r_lit[,s730,r730]`, `frun end` |
| `fdump` | — | the last `frun` block again |

- Limits: 1–1999 samples (`MAX_DATACLASS_SIZE − 1`), period 750 µs – 60 s.
- Time of sample k = k·period + `late_us` (fixed grid: lateness never accumulates).
- `w_us` = completion of the write issued after sample k (µs after its edge; −1 = no change);
  writes happen only where the LED register value changes.
- `persist=1` leaves the actinic at the last level after a clean run (sweeps without dark gaps);
  an aborted or failed run always goes dark. `led_end_mA` is the LED register read back.
- Abort: any host byte. In light sleep a UART byte only wakes the core, so the wake cause itself
  aborts; `\n` is the recommended byte (the console ignores it). The samples so far are kept.
- Results: `rc` 0, or `-20` bad argument / non-sequential upload, `-21` no table, `-22` no
  memory, `-23` AS7341 unreachable, `-24` aborted, `-4/-5/-6` ADPD (lost edge, FIFO desync, SPI).
- Code: `fmod_*` in `src/PAM.cpp` / `PAM.h` (no wire I/O), adapter in `src/do_command.h`.
  Diag-only bench verbs `tamod`, `tastep`, `tasq` behind `-DAMBIT_DIAG_TRIGGER`.

## 2. Bench results (AmbitV003, fluorescent reference paper, 2026-11-17)

Runner, acceptance test and raw data: `plans/bench_freqresp/` — `bench_freqresp.py` (B1–B4 on the
diag image: `python bench_freqresp.py --port COM14 step|levels|square|thermal`, `replot <run dir>`),
`fmod_host.py` (host side of `fwav`/`frun`/`fdump`), `fmod_hwtest.py` (§3, release image), and
`runs/261117_*` (per-run CSV, `meta.json`, `summary.txt/json`, plot). The B2 "clipping" flags in
its summary are the front-end offset step described below, not saturation.

| Check | Result |
|---|---|
| **B1 step** (`tastep`, equivalent time, 0↔254 mA) | The light follows a write within the first sample after it (d ≥ 0 clean, settled at d = 0). A write completing **134–293 µs after an edge corrupts that sample's slot B** (s630, r630 up to ±80 %). One write takes **113–148 µs**. → write after the read-out (≥ 410 µs), guard 100 µs, write budget 300 µs. |
| **B2 levels** (`tamod` static, 0…254 mA, up/down) | s_dark +13.7 counts/mA (actinic-excited fluorescence), `leaf` +3.4 counts/mA, `r_dark` and `sun` do not see the actinic. Between 192 and 224 mA s_dark and s_lit jump together by ≈ −2.6 k counts (front-end offset step; s630 continuous). PAM crosstalk at 254 mA: s630 −6.4 %, r630 −5.9 %, **F −0.5 %** (≤ 0.2 % below 224 mA). Up/down F differs by −3 % (bleaching, B4). |
| **B3 square** (`tamod`, 1/10/100 Hz) | Table exact, edges ≤ 7 µs late, no guard violations. Crosstalk static: s630 −4.2 %, r630 −4.5…−5.2 %, F +0.4…+0.9 % (shrinking with f). Writes add no noise (sd ratio 0.99–1.01). Small transient on the first sample after a step (r630). |
| **B4 thermal** (25 s off / 25 s at 254 mA / 25 s off) | F −9 % by the end of the on-phase and **−10 % after 25 s dark: the reference paper photobleaches**. r630 −11 % during on, recovers to −2 %: reversible board/LED warming, cancels in F. LED droop not separable from bleaching on this target. |

## 3. Acceptance test (release image, `fwav`/`frun`/`fdump`): 34/34

Upload of 1999 levels in 0.8 s with CRC match; non-sequential / bad-hex uploads refused; `frun`
without table → −21, below 750 µs → −20; square 10 Hz @ 500 Hz, sine 5 Hz @ 500 Hz, **sine 50 Hz
@ 1333 Hz with a write on every sample** (writes done 459–493 µs after the edge), square 100 Hz
@ 1 kHz with slots 3: `act_mA` equals the table, writes only at level changes and always inside
[read-out, edge − 100 µs], `guard_late = 0`, `max_late ≤ 7 µs`; `fdump` identical; abort after
2 s → −24 with 132 samples kept; `persist` leaves 200 mA (read back), the next run plays its own
table; no diag verbs in the release image. F scatter 0.25–0.44 % per sample on the paper.

## 4. Notebook results on the reference paper

- Dark channel `leaf` (minus its actinic-off level) vs the table: **gain 0.995–1.000, phase
  −0.13…−0.6° from 0.5 to 100 Hz**, square/multisine/chirp alike. The phase shrinks with
  frequency, so it is not timing (10 µs would be 0.36° at 100 Hz, growing with f): it is the dark
  level creeping up within each on-phase. Square harmonics match theory (h3 = 0.332 vs 1/3; 20 %
  pulse h2/h1 = 0.806, h3/h1 = 0.535 vs 0.809, 0.539).
- F: |H| ≈ 0.003–0.008 (relative F modulation per relative light modulation), phase −4…−17°
  — the instrument's crosstalk floor plus bleaching. Subtract it from leaf data.
- `s_dark` is not a clean light meter (≈ 100 ms creep after each step, offset step above
  ≈ 200 mA): the table, not a dark channel, is the carrier.

## 5. Open items

- LED thermal droop at 254 mA on a non-fluorescent white target (B4 could not separate it from
  bleaching here); a photostable fluorescence reference for crosstalk calibration.
- First leaf runs (dark-adapted, stepped sweep with settle periods, then chirp for the fast band).
- openJII JSON envelope handler for `fwav`/`frun` (console only so far).
- Ambyte binary path untouched → `plans/HW_CONFORMANCE.md` not required for this branch; re-run it
  if the fast-path helpers are ever used by `run_arr_trigger`.

## 6. Build

```powershell
cd C:\Users\LudovicoCaracciolo\Documents\Git-repo\ambit   # branch feat/fluo-freq-response
# release image (fwav / frun / fdump)
$env:PLATFORMIO_BUILD_DIR = "$env:LOCALAPPDATA\pio_build\ambit_freqresp_rel"; pio run -t upload
# bench image (+ tamod / tastep / tasq): add the flag, separate build dir
$env:PLATFORMIO_BUILD_DIR = "$env:LOCALAPPDATA\pio_build\ambit_freqresp_diag"
$env:PLATFORMIO_BUILD_FLAGS = "-DAMBIT_DIAG_TRIGGER"; pio run -t upload
```

Separate build dirs because every checkout's `platformio.ini` points at the same `build_dir`, and
an object from another tree can be linked silently. Uploads keep NVS (calibration, name).
