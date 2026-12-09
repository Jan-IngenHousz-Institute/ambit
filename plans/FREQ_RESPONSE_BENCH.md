# Branch plan: `feat/fluo-freq-response` — actinic modulation for fluorescence frequency response

> Status (2026-11-17): **implemented and hardware-tested** on AmbitV003 against a fluorescent
> reference paper (office, low ambient). Bench checks B1–B4 run with the diag verbs; the shipped
> verbs `fwav` / `frun` / `fdump` pass a 34-point acceptance test on the release image; the
> notebook `notebooks/ambit_frequency/fluo_freq_response.ipynb` (square, sine, multisine, chirps,
> stepped sweep; helpers in `notebooks/ambit_frequency/helper_ambit_frequency.py`, incl. `sine_plan()`
> for the sine limits) executes end to end on the device. Binary (Ambyte) path and router untouched.
>
> Extension (2026-12-09): `frun` takes three optional trailing arguments — **repeats** (play the
> table R times, 0 = until aborted), **output** (store / stream / average) and **far-red** — so a
> run can outlast one table (§1a). Hardware-tested on AmbitV003 (release image): the original 34
> checks unchanged and passing, plus 80 extension checks (§3a): 114/114. The notebook's §8 is a
> live long run on the stream output: an in-place plot of the last 10 periods (actinic, r630,
> s630, F) with a running lock-in gain/phase for sine and square (`Ambit.stream()`,
> `LiveModulationPlot`); stopped by its duration or a kernel interrupt.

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
| `frun` | `period_us [, slots 2\|3] [, wdelay_us] [, persist 0\|1] [, repeats] [, out 0\|1\|2] [, farred 0\|1]` | `frun: n got period_us slots wdelay_us persist quiet rc crc led_end_mA`, `frun_writes: writes errors write_min_us write_max_us guard_late max_late_us`, CSV `idx,act_mA,late_us,w_us,sun,leaf,s_dark,s_lit,r_dark,r_lit[,s730,r730]`, `frun end`. With any of the last three arguments: one more line `frun_ext:` after `frun_writes:`, and the stream / average formats of §1a |
| `fdump` | — | the last `frun` block again (a stream's rows are not kept: only its summary) |

- Limits: table 1–1999 levels (`MAX_DATACLASS_SIZE − 1`), and as many samples per stored run;
  period 750 µs – 60 s (longer floors for streams and far-red, §1a).
- Time of sample k = k·period + `late_us` (fixed grid: lateness never accumulates).
- `w_us` = completion of the write issued after sample k (µs after its edge; −1 = no change);
  writes happen only where the LED register value changes.
- `persist=1` leaves the actinic at the last level after a clean run (sweeps without dark gaps);
  an aborted or failed run always goes dark. `led_end_mA` is the LED register read back.
- Abort: any host byte. In light sleep a UART byte only wakes the core, so the wake cause itself
  aborts; `\n` is the recommended byte (the console ignores it). The samples so far are kept. Repeat
  it: a single byte landing in light sleep is not always enough (measured in §1a).
- Results: `rc` 0, or `-20` bad argument / non-sequential upload, `-21` no table, `-22` no
  memory, `-23` AS7341 unreachable, `-24` aborted, `-4/-5/-6` ADPD (lost edge, FIFO desync, SPI).
- Code: `fmod_*` in `src/PAM.cpp` / `PAM.h` (no wire I/O), adapter in `src/do_command.h`.
  Diag-only bench verbs `tamod`, `tastep`, `tasq` behind `-DAMBIT_DIAG_TRIGGER`.

## 1a. Longer runs: repeat, stream, average, far-red (2026-12-09)

`frun,<period_us>,<slots>,<wdelay_us>,<persist>,<repeats>,<out>,<farred>` — the last three are
optional; an empty token is its default (`frun,8284,2,0,0,,1` = one play, streamed). A call
without them, or with them at their defaults (`…,1,0,0`), gives the original reply byte for byte.

| Argument | Values | Meaning |
|---|---|---|
| `repeats` | 1 (default) … 2³²−1, or **0** | Play the table R times. The index wraps and the fixed grid carries on across the wrap: no stop, no re-arm; the write from the last level to the first is an ordinary write. **0 = until the host aborts** (stream or average only; ends with rc −24 and goes dark). |
| `out` | **0 store** (default) | As before: rows printed after the run. n·R ≤ 1999. |
| | **1 stream** | `frun_stream:` line + CSV header before the first edge, then **one row per sample as it is acquired** (flushed before the core may light-sleep again), then the summary block (`frun:`, `frun_writes:`, `frun_ext:`, `frun end`). No sample limit; rows are not kept on the device. |
| | **2 average** | One row per table position after the run: `pos,act_mA,count,sum_sun,sum_leaf,sum_s_dark,sum_s_lit,sum_r_dark,sum_r_lit[,sum_s730,sum_r730]` — 64-bit sums over every repeat played (mean = sum / count; an aborted run's counts differ by at most 1). No sample limit. |
| `farred` | 0 (default), **1** | The far-red treatment slots of arrun's far-red lines (ts3..ts8, `num_ts(9)`) run in every sample's sequence at the far-red current of `set_currents` (its third value), `fr_reps` pulses of 200 µs per slot. Needs slots 3 (slots 0 then means 3). Off during the warm-up. `fr_reps` = the most (≤ 255) whose train fits the period. |

- `frun_ext: repeats out total farred fr_reps fr_train_us fr_on floor_us sink_us sink_max_us rows`
  — `total` = n·R (0 = open-ended); `fr_train_us` = the far-red sequence by the bench model
  (2550 µs + 2470 µs per extra repeat), `fr_on` = 6·fr_reps·200 µs / period (lit fraction);
  `sink_us` = the time budgeted per streamed row, `sink_max_us` = the longest one measured;
  `rows` = rows printed after the run (store: got, average: n, stream: 0).
- `frun_stream: n repeats total period_us slots wdelay_us persist quiet crc farred fr_reps
  fr_train_us fr_on floor_us sink_us` — a stream's first line, before any light.
- **Refuse rather than mistime.** The shortest accepted period ("floor") = write start + 300 µs
  write budget (+ the row time for a stream), at least 750 µs. Write start: `wdelay_us`; a
  stream ≥ 1100 µs (wake + read-out); far-red ≥ the far-red sequence + 10 % (an edge into the
  train is swallowed, −4; the actinic write also waits for the train's end, so it never lands in
  the far-red tail — a window B1 never measured). Row time: the longest possible row at
  115200 baud (8 digits per raw word) + 200 µs. Below the floor: `ERROR frun -20 floor_us=<floor>`
  (with a new argument given; the original call keeps the bare `ERROR frun -20`). To ask for the
  floor, request 750 µs (`query_floor()` in `fmod_host.py`, `Ambit.floor()` in the notebook helper).
- Abort: any host byte, as before, **repeated**: a store/average until the reply starts, a
  stream every ≈ 0.1 s until the summary (`frun:`) arrives (rows keep flowing until then).
  A single `\n` that lands while the core light-sleeps can be lost without waking it —
  measured 2026-12-09, one `\n` per trial: a stream at its floor stopped 4/4, a 100 ms
  stream 0/4, the original stored call at 20 ms and at 2 ms 3/4 each, an average at 2 ms
  4/4; the second byte stopped every run that the first did not. What was acquired is
  delivered in every mode.
- Floors on AmbitV003 (table + options; the row width counts the last index's digits):

| Run | Floor | Rate |
|---|---|---|
| store, any repeats, no far-red | 750 µs | 1333 Hz (unchanged) |
| stream slots 2, ≤ 100 samples / 1000–9999 / open-ended | 8110 / 8284 / 8804 µs | 123 / 121 / 114 Hz |
| stream slots 3, 1000 samples | 9759 µs | 102 Hz |
| far-red store (fr_reps 1, train 2550 µs, fr_on 0.386) | 3105 µs | 322 Hz |
| far-red stream slots 3, 400 samples | 11464 µs | 87 Hz |
| far-red at 20 ms / 100 ms / ≥ 0.7 s | fr_reps 7 / 36 / 255 | fr_on 0.42 / 0.43 / 0.31 at 1 s |

Examples: `frun,750,2,0,0,39` (a 50-level table 39 times, stored: 1950 samples at 1333 Hz) ·
`frun,8284,2,0,0,30,1` (100 levels × 30 streamed: 3000 rows) · `frun,8804,2,0,0,0,1` (streamed
until `\n`) · `frun,1000,2,0,0,50,2` (100 positions × 50 repeats averaged: 5000 samples → 100
rows) · `frun,3105,3,0,0,19,0,1` (far-red, stored) · `frun,11464,3,0,0,4,1,1` (far-red, streamed).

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

(`fmod_hwtest.py` checks 1–10; still 34/34 on the extended firmware, 2026-12-09.)

Upload of 1999 levels in 0.8 s with CRC match; non-sequential / bad-hex uploads refused; `frun`
without table → −21, below 750 µs → −20; square 10 Hz @ 500 Hz, sine 5 Hz @ 500 Hz, **sine 50 Hz
@ 1333 Hz with a write on every sample** (writes done 459–493 µs after the edge), square 100 Hz
@ 1 kHz with slots 3: `act_mA` equals the table, writes only at level changes and always inside
[read-out, edge − 100 µs], `guard_late = 0`, `max_late ≤ 7 µs`; `fdump` identical; abort after
2 s → −24 with 132 samples kept; `persist` leaves 200 mA (read back), the next run plays its own
table; no diag verbs in the release image. F scatter 0.25–0.44 % per sample on the paper.

### 3a. Extension checks (2026-12-09, AmbitV003, release image; `fmod_hwtest.py` 11–15)

- **Original reply unchanged**: the original call and `…,1,0,0` give the original layout (key
  order, CSV header, no new line); the original ERROR strings are unchanged.
- **Repeat (store)**: a 0→254 mA ramp of 50 levels × 39 at 750 µs (the wrap is the largest step,
  a write after every sample) and a 40-level square × 25 at 2 ms: `act_mA == table[k mod n]`,
  writes exactly at level changes incl. the wrap, inside [read-out, edge − 100 µs],
  `guard_late = 0`; **|late_us| at the wrap samples ≤ 5 µs** over four full test runs, never
  above the same run's maximum elsewhere (2–8 µs); `fdump` identical; R = 0 and n·R > 1999 refused when stored.
- **Stream**: 100 levels × 30 = **3000 rows at the 8284 µs floor** — all present and in order,
  `max_late` 8 µs, `guard_late = 0`, longest row 4.8 ms (budget 6.9 ms); 1 µs below the floor
  refused with the floor; slots 3 at 9759 µs; an **open-ended stream aborted after 4 s**: rc −24,
  ≈ 450 rows in order, summary and `frun end`, the device answers.
- **Average**: 100 positions × 50 at 1 kHz (5000 samples): counts 50, `act_mA` per position,
  `fdump` identical. 20 positions (0 / 40 mA) × 60 at the stream floor, run **streamed –
  averaged – stored – streamed**. Separate runs drift apart by more than a 60-repeat mean's noise
  (0.1–6 counts per channel between consecutive runs, in any mode order), so one offset per
  channel and level is removed (< 0.01 %) and the per-position means are compared: **the
  average equals the stored run at every position** (max |z| ≈ 2–3 over 120 means), and the
  streams away from the actinic steps. **The first sample after an actinic step reads slightly
  higher when streamed**: `leaf` +1.7…+2.6 counts, `s_lit` up to +1.2 (< 0.01 % of the level), |z| 6–8, the
  same in every stream/average pair and absent between stored and averaged runs — a stream keeps the
  core printing through the ≈ 5 ms after the write, a stored or averaged run sleeps. A
  one-position slip would give |z| ≥ 47. Open-ended average aborted: counts
  `got // n + (pos < got % n)`.
- **Far-red**: refused with slots 2; **store at its 3105 µs floor, 1900 samples: rc 0, no lost
  edge**, writes 2919–2949 µs after the edge (after the train), `max_late` 7 µs; stream + far-red
  at 11464 µs, 400 samples; `fr_reps` maximised (7 / 36 / 255 at 20 ms / 100 ms / 1 s); at the
  floors of the long trains — 98200 µs for 36 repeats, 693223 µs for 255 (train 0.63 s) — no lost
  edge, `max_late` 2 µs, and 1 µs below each floor one repeat fewer: the bench model + 10 % holds
  on this unit up to the longest train. An open-ended far-red average at 100 ms aborted cleanly;
  an ordinary slots-3 run afterwards gives the original reply.
- Host side: `fmod_host.py` and the notebook helper read whole lines (pyserial's readline timeout
  covers the whole call and can hand back half a CSV row) and re-read a stored/averaged reply
  with `fdump` if a row is missing or broken. One earlier run of the test failed two checks of
  the original sine run in the way a lost row would (timing clean, four reruns clean); not
  confirmed as the cause, but the parser no longer drops a split row silently.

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

- Whether an actinic write during the far-red tail disturbs the next sample is not measured:
  the write waits for the train's end instead (the far-red floor pays for it).
- The stream's row budget assumes 8-digit raw words (worst case); measured rows take ≈ 4.7 ms of
  the 6.9 ms budgeted (slots 2). A tighter budget would bring the floor near 6.2 ms (≈ 160 Hz).
- A streamed run's first sample after an actinic step differs by < 0.01 % from a stored or
  averaged one (§3a). Negligible for F so far; for step-edge analysis prefer store/average, or
  check on a leaf whether it matters.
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
