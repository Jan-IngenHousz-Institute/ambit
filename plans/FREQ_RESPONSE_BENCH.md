# Branch plan: `feat/fluo-freq-response` — actinic modulation for fluorescence frequency response

> Status (2026-11-17): **implemented and hardware-tested** on AmbitV003 against a fluorescent
> reference paper (office, low ambient). Bench checks B1–B4 run with the diag verbs; the shipped
> verbs `fwav` / `frun` / `fdump` pass a 34-point acceptance test on the release image; the
> notebook `notebooks/ambit_frequency/fluo_freq_response.ipynb` (square, pulse, sine, multisine,
> chirps, stepped sweep; helpers in `notebooks/ambit_frequency/helper_ambit_frequency.py`) executes
> end to end on the device. Binary (Ambyte) path and router untouched.
>
> 2026-12-10/11: every notebook section is now settings → plan → run → analyse: the user gives a
> frequency, the light's offset and amplitude (and the wave's own settings), and `plan_*()` picks
> the table and sampling with whole samples per period, no gap between repetitions and the most
> gain/phase information per second (§1c). Every waveform ran 5 minutes on AmbitV003 (§1c).
> 2026-12-11, on the reference paper: every section 10 minutes and every waveform at its lowest and
> highest frequency 5 minutes, all gapless (§1d: 165 Hz streamed, 277.8 Hz stored, down to 0.01 Hz);
> fixed the chirp analysis's lowest bins, the lock-in's drift term, squares at Nyquist; the leaf check
> showed the light (or the leaf channel) is not proportional to the LED current (§1d).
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
  stream ≥ its read-out (1100 µs when the core light-sleeps through the sequence, 600 µs in WFI;
  a stream uses the quietest mode whose floor its period meets — 2026-12-10, §1b); far-red ≥ the
  far-red sequence + 10 % (an edge into the
  train is swallowed, −4; the actinic write also waits for the train's end, so it never lands in
  the far-red tail — a window B1 never measured). Row time: the longest possible row at the
  reply baud (8 digits per raw word) + 200 µs. Below the floor: `ERROR frun -20 floor_us=<floor>`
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
| stream slots 2, ≤ 100 samples / 1000–9999 / open-ended | 7610 / 7784 / 8304 µs (was 8110 / 8284 / 8804 before §1b) | 131 / 128 / 120 Hz |
| stream slots 3, 1000 samples | 9259 µs (was 9759) | 108 Hz |
| stream at 2 / 3 / 4 Mbaud reply (§1b), slots 2, 1000–9999 / open-ended | 1485 / 1356 / 1292 µs · 1515 / 1376 / 1307 µs | 673 / 737 / 774 Hz · 660 / 727 / 765 Hz |
| far-red store (fr_reps 1, train 2550 µs, fr_on 0.386) | 3105 µs | 322 Hz |
| far-red stream slots 3, 400 samples | 11464 µs | 87 Hz |
| far-red at 20 ms / 100 ms / ≥ 0.7 s | fr_reps 7 / 36 / 255 | fr_on 0.42 / 0.43 / 0.31 at 1 s |

Examples: `frun,750,2,0,0,39` (a 50-level table 39 times, stored: 1950 samples at 1333 Hz) ·
`frun,8284,2,0,0,30,1` (100 levels × 30 streamed: 3000 rows) · `frun,8804,2,0,0,0,1` (streamed
until `\n`) · `frun,1000,2,0,0,50,2` (100 positions × 50 repeats averaged: 5000 samples → 100
rows) · `frun,3105,3,0,0,19,0,1` (far-red, stored) · `frun,11464,3,0,0,4,1,1` (far-red, streamed).

## 1b. Fast reply baud and back-to-back repeats (2026-12-10)

Goal: play any event (a table) over and over **with the smallest possible gap between
repetitions**, `REPEAT = 0` meaning until the host stops it. At 115200 baud the link carries
≈ 120 streamed rows/s, so a table sampled at 0.4–1 kHz could only be repeated as separate stored
runs, each followed by ≈ 9 s of row transfer. Two changes:

**Reply baud** — `frun,…,<farred>,<baud>` and `fdump[,<baud>]` (eighth / first optional argument;
absent or 0 = 115200, else 115200 … 4 000 000). UART0 stays at 115200 for everything else (Ambyte
wire, banner, every other verb); only that command's reply runs at `baud`:

1. the device prints `frun_baud: <baud>` at 115200, flushes, switches;
2. the host switches its port and sends `G`; the device waits ≤ 2 s for it (other bytes dropped);
   no `G` → back to 115200, `ERROR frun_baud <baud>`, and the reply continues at 115200 (a stream
   is called off before any light, rc −24: its rows were budgeted for the faster line);
3. the reply; after its last line (`frun end`) the device flushes and returns to 115200; the host
   switches back once it has read that line.

A stored or averaged run switches only after the run (the measurement never waits on the host); a
refusal before any sample never switches. Any byte at any baud still aborts. A stream's floor
counts its rows at the reply baud. Firmware without the option ignores the token (BAD COMMAND to
the leftover): the notebook helper probes with `frun,0,…,<baud>` (refused while parsing, echoes
`baud=`) and checks the bridge with an `fdump,<baud>` (`connect()` → `frun_baud_ok`, `link_ok`).

**Stream quiet mode** — a stream used to assume ≥ 3 ms periods and always light-slept through the
sequence (read-out done 1100 µs after the edge). With fast rows that assumption no longer holds:
a stream now uses the quietest mode whose floor its period meets — light sleep (read-out 1100 µs)
or WFI (600 µs). Every period accepted before still sleeps; the periods between the WFI floor and
the sleep floor are new and run in WFI (`quiet=1` in the header). The floors at 115200 drop by
500 µs (table in §1a). Rows are still flushed before the sink returns, so no row is on the line
during a sequence.

Bench (AmbitV003 on COM3, CH9102 bridge):

| reply baud | stream floor (3000 / open) | 1999-row stored reply | 20 000-row stream at its floor | row time (budget) |
|---|---|---|---|---|
| 115200 | 7784 / 8304 µs | 8.7 s | (3000 rows, `fmod_hwtest.py`) | 4672 (6884) µs |
| 2 M | 1485 / 1515 µs | 0.58 s | all rows, in order, `max_late` 6 µs | 479 (590) µs |
| 3 M | 1356 / 1376 µs | 0.41 s | all rows, in order, `max_late` 4 µs | 400 (460) µs |
| 4 M | 1292 / 1307 µs | 0.34 s | all rows, in order, `max_late` 6 µs | 361 (395) µs |

5 stored 1999-row replies per baud: no broken row, no re-read. Default reply baud 2 M (CH340-type
bridges stop at 2 M; 4 M leaves 34 µs of row margin). A lost `G` (forced: host listening at
1 Mbaud) → device back at 115200 after 2 s, helper back after 2.5 s, next stream normal.
Noise at constant light (100 mA, 1500 samples, two alternating rounds): F's relative sd
2.3–2.8 % for a stored run (sleep), a stream at 1.6 ms (WFI) and a stream at 2.2 ms (sleep) alike
— the run-to-run spread is larger than any mode difference at 630 nm (this unit, no fluorescent
target; the WFI penalty of the original quiet-mode bench was on the far-red slot).

**Back to back** — `Ambit.repeat(name, table, period_us, R)` (notebook helper) takes the way with
the smallest gap: table × R ≤ 1999 → one stored run with `repeats` (gapless at any rate); longer
and period ≥ the stream floor → one stream (gapless, no limit); faster → stored runs of as many
whole tables as fit, back to back from a worker thread (persisted, so the light holds the table's
last level in between; gap = the reply + the restart: 0.45–0.59 s at 2 M). `R = 0` until the
kernel is interrupted (stream and stored runs both stop cleanly, rc −24, light off). Every cell of
`notebooks/ambit_frequency/fluo_freq_response.ipynb` has a `REPEAT` parameter on top of this,
with a live view (last repetition over the mean, one point per repetition) and analysis of the
mean repetition. `fmod_hwtest.py` re-run on this firmware: 114/114 (115200 paths unchanged);
`fmod_repeat_bench.py COM3` (reply baud at 2/3/4 M, lost handshake, every `repeat` way, `REPEAT 0`
stopped by an interrupt in stream and stored-run mode): 33/33.

## 1c. Planned experiments: frequency, offset, amplitude in — table and sampling out (2026-12-10)

Goal: the notebook asks only for what the experiment is — a frequency (a band for a multisine or
chirp, a list for a sweep), the light's **offset** (the light at the bottom of the wave) and
**amplitude** (how far above it the wave rises: the light spans offset … offset + amplitude mA),
the wave's own settings and `REPEAT` — and the helper picks the table, the sample period and how
to play it, **without jitter between repetitions and with the most gain/phase information per
second**. Helper section "experiments: plan → run → analyse":

| Plan | One `REPEAT` event | Wave-specific settings |
|---|---|---|
| `plan_square(freq, offset_ma, amplitude_ma, repeat, duty=0.5)` | one period ("pulse" when duty ≠ 0.5) | `duty` |
| `plan_sine(freq, offset_ma, amplitude_ma, repeat)` | one period (≥ 8 samples) | — |
| `plan_multisine(f_lo, f_hi, offset_ma, amplitude_ma, repeat, n_tones=10, phases="minimax")` | one table = one period of `f_lo` | tones on odd multiples of `f_lo`, log-spaced, top tone ≥ 4 samples per period |
| `plan_chirp(f_start, f_end, offset_ma, amplitude_ma, repeat, kind="log", shape="sine", duration_s=None)` | one sweep | `kind` linear / log / quadratic, `shape` sine / square; automatic duration ≥ 2 cycles of the lowest frequency |
| `plan_sweep(freqs, offset_ma, amplitude_ma, repeat=1, periods=6, settle=1, duty=0.5)` | the whole stepped sweep | every point planned as `plan_square`; settle periods dropped from the analysis |

`print(plan)` states what will be played and what was given up (frequency nudged, duty rounded,
the alternatives with their error ratio); `plan.preview()` draws the table; `amb.run(plan)` plays it
with a live view (`REPEAT 0`: until the kernel is interrupted, light off, partial data kept);
`analyse(rep)` gives gain and phase per channel with standard errors. Every notebook section is
three cells: settings + plan, run, analyse.

**Jitter.** The case that started this (`square(60, 5000, 1000, duty=0.2)`, analysed at 1 Hz)
had 3.33 samples per period at 200 Hz: periods of 3, 3 and 4 samples, an on part of 0.67 samples.
`square()` also had a float edge (`(f·t) % 1` landing just under a whole cycle put one sample per
few periods on the wrong side; the old 1 Hz pulse had 41 on-samples in one of five periods, 40 in
the others); fixed with a tolerance and checked on 129 250 whole-sample cases. The plans rule
the class out by construction:

- every modulation period is the same whole number of samples, the sample period a whole number of
  µs; the frequency moves ≤ 0.1 % onto that grid when it must (printed), and an exact frequency is
  taken whenever it costs ≤ 15 % of the sampling rate;
- a pulse's on part is a whole number of samples, duty within 0.5 % of a period (else the nearest,
  noted); a multisine's tones are whole cycles of its table;
- repetitions follow each other on one sample grid with no gap: one stored run when REPEAT × table
  ≤ 1999 samples, else one stream. Stored runs back to back (gap ≈ 0.13 s + the reply, ≈ 0.4–0.6 s
  at 2 Mbaud) only when nothing gapless fits, or with `prefer="rate"`.

What the AMBIT adds is small: sample edges ≤ 7 µs late, and the light's write instant (`w_us`)
has sd 3–7 µs (0.6–3.3 µs with `wdelay` pinned — not used: < 0.2° at 100 Hz).

**Rate.** Information per second for gain and phase ∝ sampling rate / noise². The AMBIT's quiet
mode around a sample sets the noise (AmbitV003, constant 100 mA, 1500 samples, three alternating
rounds; F relative sd after a quadratic detrend):

| way | sample period | sequence | F sd / mean |
|---|---|---|---|
| stored | 750 µs | busy-wait | 4.0–4.9 % |
| stored | 850 µs | busy-wait | 3.7–4.4 % |
| stored | 900 µs | WFI | 2.3–3.3 % |
| stored | 1000 µs | WFI | 2.0–2.2 % |
| stored | 1515 µs | light sleep | 2.0–2.4 % |
| stream (2 Mbaud) | 1515 µs (floor) | WFI | 2.6–2.8 % |
| stream (2 Mbaud) | 2100 µs | light sleep | 2.2–2.4 % |

So a plan never samples faster than 900 µs (1111 Hz in WFI carries ≈ 2.4× the information of
750 µs busy-waiting), and the ways are scored rate / noise² with noise 1.0 (stored), 1.2 (stream
below its sleep floor), 1.05 (stream in light sleep), back-to-back stored runs × their duty. The
gapless way with the best score wins; the printed alternatives give the error ratio √(score
ratio) in the same time.

**Analysis.** Periodic waves: lock-in over all periods against the zero-order-hold light,
± = standard error over ≈ 2 s blocks, figure = the mean period ± sd plus F's gain and phase per
block. Multisine: tones from the mean table, ± over tables. Chirp: log bins from the mean sweep,
± over sweeps. Sweep: mean ± sd over sweeps ("n/a" for one). The dark `leaf` channel is the light
check: its dark level is the 0 mA samples, or the intercept of leaf vs light when no sample is at
0 mA (the minimum biased the gain to 1.25 with an offset).

**Checks.** Offline (`plans/bench_freqresp/fmod_plans_offline.py`, no AMBIT): 17 640 periodic
plans (0.03–200 Hz × 5 duties × 5 REPEATs) — whole samples, duty, frequency within 0.1 %, period
≥ 900 µs, store only when it fits — 0 bad; multisine tones whole odd cycles; chirps plan; refusals
raise; synthetic runs through every analysis and live view give leaf gain 1.000 at 0°; lost and
reordered rows fold into whole repetitions only; the chirp analysis bands below.

**Lost rows.** The device sends every streamed row, in order, but on this PC the USB-serial
driver (CH9102, Windows, 2 Mbaud) now and then mangles ≈ 0.1 s of a stream: twice in two
5-minute 10 Hz sine streams (89 and 90 rows lost, in one burst each), none in ≈ 25 min of the
other waveforms. The broken lines show chunks handed over out of order — row 91619's first 21
bytes glued to the whole of row 91597. It is not the host reading late: a reader stalled for 0.1
… 4 s on purpose loses nothing (the driver buffers ≥ 138 kB), and bursts of process launches
during a 100 s stream caused no loss either. `Repeats` used to fold by row count, so a lost row
shifted every later row against the table: the mean period, the multisine and chirp means and the
leaf check went wrong while the time-based lock-in stayed right. Now `Repeats` keeps whole
repetitions only: rows whose `act_mA` is not the table's at their `idx`, whose `idx` does not sit
between its neighbours' (glued pieces) or that come after a later row (reordered) are dropped,
and every repetition a hole touches, on either side, is left out (`rep.lost`, `rep.dropped`;
printed, and in the analysis header). A sweep point that lost a sample is played again (≤ 2
times). Stored runs are re-read with `fdump` when a row breaks, as before.

**5-minute run of every waveform** (`plans/bench_freqresp/fmod_notebook_soak.py`, 2026-12-10,
AmbitV003 on COM3, no target in front, office light; the notebook as shipped with `REPEAT = 0`,
each run stopped by a kernel interrupt after 305 s; 2459 s in all):

| Section | Plan | Played | F gain ± SE | F phase ± SE | Leaf check |
|---|---|---|---|---|---|
| square 2 Hz, 0→254 mA | stream 660.1 Hz, 330 per period, 2.0002 Hz | 608 periods, 304.4 s, no gap | 0.02821 ± 0.00018 | −174.6 ± 0.2° | 0.969 @ −1.6° |
| pulse 1 Hz, 20 % | stream 625 Hz, 625 per period (125 on), exactly 1 Hz | 304 periods, 304.4 s, no gap | 0.01120 ± 0.00014 | −172.3 ± 0.3° | 0.946 @ −2.2° |
| sine 10 Hz | stream 660.1 Hz, 66 per period, 10.001 Hz | 3043 periods, 304.5 s, no gap; 89 rows lost (14 broken lines) | 0.02800 ± 0.00023 | −178.6 ± 0.2° | 0.769 @ −0.6° (rows misaligned) |
| multisine 0.5–49.5 Hz, 10 tones | stream 625 Hz, 1250-sample table | 152 tables, 304.2 s, no gap | 0.025–0.030 | −162…−179° (± 0.7–2.7°) | 0.87–1.21 |
| log chirp 0.5→50 Hz, sine | stream 499.5 Hz, 4 s sweeps | 75 sweeps, 303.8 s, no gap | 0.027–0.035 (± 0.0005–0.0007) | −174…−181° (± 0.8–1.3°) | 0.93–0.99 |
| linear chirp 0.5→50 Hz, sine | as above | 75 sweeps, 303.9 s, no gap | 0.025–0.034 | −125° at 0.96 Hz, else −171…−182° | 0.88–1.14 |
| quadratic chirp 0.5→20 Hz, square | as above (25 samples per period at 20 Hz) | 75 sweeps, 303.9 s, no gap | 0.014–0.025 | −165…−179° | 0.86–1.15 |
| stepped sweep 0.5–100 Hz | 0.5–1 Hz streamed at 625 Hz, 2 Hz stored at 500 Hz, 5–100 Hz stored at 1 kHz | 9 sweeps (the 10th stopped and not used) | 0.023–0.031 (sd over sweeps 0.005–0.009) | −159…−176° | ≈ 1, except 5 and 100 Hz (one bad sweep; sd > 1) |

Every run streamed or stored with no gap, kept `max_late` ≤ 7 µs and `guard_late` 0, and stopped
cleanly on the interrupt (light off, data kept). F here is not a leaf: with nothing in front of
the head it is the crosstalk floor, drifting (the square's per-block F gain fell from 0.037 to
0.026 over the first 50 s, then held). The leaf check is noise-limited for the same reason (the
dark channel sees ≈ 7 counts of modulation); on the reference paper it reads 0.995–1.000 (§4).
Findings, fixed after the run:

- the sine lost 89 of 200 961 rows; folding by row count misaligned everything after the burst
  (a spike in the mean-period r630, leaf 0.77): see **Lost rows** above;
- the linear chirp's lowest bin (0.96 Hz, −125°, leaf 1.14 @ +6°) gets ≈ 10 % of the median
  bin's light: a linear sweep hurries through its low end (most of that error turned out to be the
  analysis, fixed in §1d). `Plan.analysis_band` now starts where
  every log bin holds the sweep for ≥ 25 % of the median bin's time: 1.47 Hz for this chirp, log
  and quadratic chirps unchanged (0.75 Hz);
- the sweep's leaf outliers at 5 and 100 Hz are not room light (leaf at 0 mA, 1 kHz: 0.08 counts
  at 100 Hz against 2.4 counts of noise): the leaf sees ≈ 7 counts of the light, its relative gain
  divides by that and swings with a few counts of baseline drift. `analyse()` now says so when the
  leaf sees < 50 counts of the light.

**Notebook as shipped** (2026-12-11, AmbitV003; the leaf channel now sees the light well, and F
is 0.0006–0.017, the order of the reference paper's 0.003–0.008; outputs saved in the notebook):
223 s, every section gapless, no row lost. Leaf check: square, pulse and every sweep point
0.99–1.006 @ −0.2…−0.6°; sine 0.979 with h2 0.05 @ 180°; multisine 0.93–1.04; log chirp 0.94–1.05
(0.85 in its lowest bin). The waves with many levels read a few % low where two-level waves read
1: the light looks slightly sublinear in the LED current (the sine's second harmonic at 180° is
compression), which a two-level wave cannot show. If so, F's gain from a sine, multisine or chirp
carries the same factor: confirmed on the reference paper, §1d.

## 1d. Ten minutes per waveform and the frequency limits, on the reference paper (2026-12-11)

AmbitV003 on COM3, fluorescent reference paper in front of the head, office light, the firmware of
b247f3b (built before that commit: it reports 1.4.0-4-g4ad5253-dirty). Three runs: every notebook section for 10 minutes (`fmod_notebook_soak.py <out> 605`, the
notebook and helper of 8ac6e91, `REPEAT = 0`, each run stopped by a kernel interrupt; 4862 s); every
waveform at its lowest and highest frequency for 5 minutes (`fmod_edges.py <out_dir> 305`; 3995 s;
the three chirps played again for 921 s once their analysis was fixed); and a slow staircase of the
light (`fmod_ledcurve.py`, 71 s). Every run streamed or stored **with no gap, `max_late` ≤ 8 µs,
`guard_late` 0**, and stopped cleanly on the interrupt (light off, data kept).

**Every notebook section, 10 minutes:**

| Section | Played | Leaf check (gain @ phase) | F gain |
|---|---|---|---|
| square 2 Hz, 0→254 mA | 1208 periods, 604.4 s | 1.0015 ± 0.0001 @ −0.28°; h3 0.333 (1/3) | 0.0019 ± 0.0001 |
| pulse 1 Hz, 20 % | 603 periods, 604.4 s; 97 samples lost in one USB burst: the one repetition it touched left out | 1.006 @ −0.17°; h2 0.814, h3 0.544 (0.809, 0.539) | 0.0006 |
| sine 10 Hz | 6046 periods, 604.6 s | 0.980 @ −0.18°; h2 0.0185 @ −177° | 0.0007 |
| multisine 0.5–49.5 Hz | 302 tables, 604.2 s | 0.945–0.960 @ −0.9…+0.8° | 0.0005–0.0037 |
| log chirp 0.5→50 Hz, sine | 150 sweeps, 603.9 s | 0.96–0.98 from 4 Hz; 0.87, 1.06 in the lowest bins † | 0.0005–0.0026 |
| linear chirp 0.5→50 Hz, sine | 150 sweeps, 603.9 s | 0.96–0.98 from 3.6 Hz; 0.87, 0.91 below † | 0.0006–0.0028 |
| quadratic chirp 0.5→20 Hz, square | 150 sweeps, 603.9 s | 0.98–1.01 from 3.3 Hz; 0.82–1.23 below † | 0.0007–0.0036 |
| stepped sweep 0.5–100 Hz | 17 sweeps (the 18th stopped, not used) | 0.996–0.997 (sd 0.002) @ −0.07…−0.35° | 0.0027–0.0054 (sd 0.0015) |

† the chirp analysis, fixed below.

**The lowest and highest frequency of every waveform, 5 minutes each** (0→254 mA; `REPEAT = 0`
unless said; F's two light references compared where it matters):

| Case | Plan | Played | Leaf check | F |
|---|---|---|---|---|
| square 0.01 Hz | stream 20 Hz, 1999 samples per period | 3 periods | 0.953 ± 0.004 @ +2.1° | 0.057 @ +89° |
| square 165.0 Hz (highest gapless) | stream 660 Hz, 4 per period | 50 331 periods | 1.0012 @ +0.03°; h2, h3 n/a | 0.0008 |
| pulse 0.01 Hz, 20 % | stream 20 Hz | 3 periods | 1.02 ± 0.05 @ +0.5°; h2 0.809, h3 0.533 | 0.022 @ +95° |
| pulse 132.0 Hz, 20 % | stream 660 Hz, 5 per period (1 on) | 40 262 periods | 1.0056 @ −0.32°; h2 0.9996 (1) | 0.0007 |
| sine 0.01 Hz | stream 20 Hz | 3 periods | 0.950 ± 0.006 @ +6.4° | 0.056 @ +89° |
| sine 82.5 Hz | stream 660 Hz, 8 per period | 25 165 periods | 0.953 @ +0.04° | 0.0011 |
| multisine 0.01–3.99 Hz | stream 20 Hz, 1999-sample table | 3 tables | 0.91 @ +4.2° (0.01 Hz) … 0.98 (≥ 0.15 Hz) | 0.056 @ +86° (0.01 Hz) falling as 1/f to 0.002 |
| multisine 1–163 Hz | stream 660 Hz, 660-sample table | 304 tables | 0.944–0.962 @ −0.3…+0.3° | 0.0007–0.0039 |
| log chirp 0.02→2 Hz, sine (100 s) | stream 20 Hz | 3 sweeps | 0.955–0.99 @ +4.4° (0.04 Hz) … −0.2° | 0.034 @ +29° (0.04 Hz) … 0.0024 |
| log chirp 1→82.5 Hz, sine | stream 660 Hz, 8 per period at the top | 100 sweeps | 0.96–0.98 @ ±0.5° | 0.0004–0.0022 |
| log chirp 1→165 Hz, square | stream 660 Hz, 4 per period at the top | 100 sweeps | 0.996–1.005 @ −0.4…+0.02° | 0.0008–0.0020 |
| sweep 0.02, 0.05, 0.1 Hz (REPEAT 1) | streams at 40–200 Hz, 1999 per period | 1 sweep, 324 s | 0.924 @ −2.8°, 0.999, 1.001 | 0.034 @ +60°, 0.021 @ +8°, 0.013 @ −26° |
| sweep 50–277.8 Hz | stored runs at 800–1111 Hz, 4–20 per period | 325 sweeps | 0.9993–0.9998 (sd 0.002–0.003) @ −0.06…−0.11° | 0.0019–0.0036 (noise) |

- **Highest.** Gapless without end, a stream at its 660 Hz floor: square and square chirp 165 Hz
  (4 samples per period), 20 % pulse 132 Hz (5: 1 on), sine and sine chirp 82.5 Hz (8), multisine
  top tone 163 Hz (4). When REPEAT events fit one stored run (≤ 1999 samples), 1111 Hz sampling:
  square 277.8 Hz (REPEAT ≤ 499), sine 138.9 Hz; a stepped sweep is stored point by point and
  reaches 277.8 Hz at any REPEAT. Back-to-back stored runs (gaps) go no higher. Two-level waves
  read 1.001–1.006 on the leaf at the top: light and samples stay locked to the last sample.
- **Lowest.** The planner goes down to 8.3e-6 Hz (1999 samples × 60 s), always gapless; the table
  is the practical limit: one period is ≤ 1999 samples, so 0.01 Hz samples at 20 Hz. Down there
  the paper stops being a clean reference: **F is the paper's photobleaching**, an integrator
  (phase +86…+95°, gain ∝ 1/f: 0.057 at 0.01 Hz, 0.027 at 0.03, 0.016 at 0.07, at the floor from
  ≈ 0.5 Hz), and **the leaf check falls to 0.91–0.95 with a 2–6° lead** at 0.01–0.02 Hz: the light
  the leaf channel sees falls a few % during a 50 s on-phase (the staircase's up/down difference
  below, LED warming or the paper's own fluorescence in that channel).
- **F on the paper is the instrument's floor** above ≈ 0.5 Hz: ≤ 0.005 relative F modulation per
  relative light modulation from 0.5 to 278 Hz, with no stable phase (the 10 Hz sine's 2 s blocks
  wander from −150° to −25° and back over the first 200 s; multisine tones sit at the level of the
  unexcited bins, 1e-4 … 1e-3). s630 and r630 each fall with the light (gain 0.006–0.024, phase
  +169…+177°: crosstalk); their ratio cancels it to < 0.005. A leaf's F modulation is read against this floor.
- **F's light reference at the top.** The analysis takes the light as held for a whole sample
  (`zoh`: right for a target slower than a sample); a target that follows the light at once is
  read at the sample instant. The two differ by 360·f·(T/2 − w) and ×1/sinc(f·T), w = the write
  instant after the edge: ≈ 680 µs in a 1515 µs stream, close to T/2, so 4.8° and ×1.111 at 165 Hz
  (4 per period), 3.5° ×1.069 at 132 Hz, 2.2° ×1.026 at 82.5 Hz, 0.1° at 0.01 Hz.

**Fixed after these runs** (offline checks for each; `fmod_plans_offline.py`):

- **Chirp analysis.** `tf_chirp` took a straight line (drift) out of the response before the FFT
  but not out of the light, so the slope a sweep's own table has went into the light's lowest
  lines only. A noiseless instantaneous channel then read 0.886 / 1.089 in a log chirp's lowest
  bins and 0.812 / 1.222 in the square chirp's, and ± 1–4 % up to ≈ 10 Hz — the paper's leaf
  numbers bin for bin (square chirp above 3 Hz: 0.977, 1.017, 0.989, 0.995, 0.984 synthetic;
  0.979, 1.015, 0.987, 0.992, 0.981 measured). The same line now comes out of both: synthetic
  chirps read 1.000 @ 0.00° in every bin, and played again the square chirp 1→165 Hz reads
  0.996–1.005 in every bin (0.887 / 1.068 before). The no-target run's linear-chirp bin at 0.96
  Hz (§1c) was mostly this; the dwell-based band stays (those bins have the largest errors).
- **Lock-in drift term.** The response was fitted with a drift term, the light without: over a few
  periods the term takes a share of the fundamental from the response alone (a 20 % pulse over 3
  periods read 0.969 @ +2.6° on an ideal channel). Both get the same fit now (also `tf_multisine`).
- **Nyquist.** A square or pulse keeps ≥ 4 samples per period (at 2 a square sits at half the
  sampling rate, where the fit has no sine part: gain 1.1–1.4× and no phase); a lock-in refuses
  f ≥ fs/2 and prints harmonics at or above it as `n/a` instead of an alias.
- **The slowest chirps** were planned with a sample period above the firmware's 60 s (failing
  only at `amb.run`) and could get an empty analysis band; the period is capped at 60 s, a chirp
  with nothing to analyse is refused, and the "narrow the band" hint counts the 60 s cap.

**The light against the current** (`fmod_ledcurve.py`: 0, 4 … 254 … 4 mA, 140 ms per level, two
rounds; median of each level's last 3 samples). Two-level waves from 0 mA read 1.00 on the leaf,
waves with many levels 0.94–0.98 at every frequency, the second harmonic at 180°. A two-level wave
from 0 mA cannot show a static curve (two currents, two light levels: the relative modulation is
the same whatever the curve); a sine and a multisine can. The leaf channel's staircase curve,
against the line through 0 and 254 mA: 0.09 at 4 mA, 0.47 at 10, 1.14 at 20–50, 1.04 at 100, 1.00
above 150. Through that curve alone the leaf check should read sine 10 Hz 0.976 (measured 0.980),
sine 82.5 Hz (8 levels) 0.963 (0.953), multisine 0.941–0.953 (0.945–0.960), square 1.000 (1.0015):
**the many-level shortfall is a static curve between the current and the leaf channel's reading**.
Which of the two bends is open: `s_dark` (the paper's actinic-excited fluorescence) bends the
other way, smoothly (0.30 at 4 mA, 0.84 at 30, 1.03 at 254 against its own line through 190 mA),
so at least one channel is not linear in the light. Going down the staircase reads 0.3–3.9 % of
full lower than going up at the same current (larger at higher current): a slow, history-dependent
loss of light (the low-frequency leaf lead above). Until the light is calibrated against an
independent meter, F's gain from a sine, multisine or sine chirp carries a few % of this; square,
pulse and the stepped sweep from 0 mA do not.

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
  −0.13…−0.6° from 0.5 to 100 Hz**, square/multisine/chirp alike. (On 2026-12-11 the same kinds of
  waves over 0–254 mA read 0.94–0.98 on the paper where two-level waves read 1.00, §1d; what
  changed between the two runs — paper placement, its bleaching, the head — is not known.) The phase shrinks with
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
- The USB-serial burst that loses ≈ 90 rows of a 2 Mbaud stream every few minutes (§1c): seen
  only with the CH9102 on this Windows PC so far, and its trigger is unknown (not reading late,
  not process launches). Worth trying another driver version or bridge, or 3 Mbaud. The helper
  drops what it breaks, so it costs repetitions, not correctness.
- Run the notebook on a leaf (done on the reference paper, §1d).
- The light against the LED current (§1d): the leaf channel and `s_dark` bend opposite ways, so
  measure the light with an independent linear meter (a calibrated photodiode or PAR sensor at the
  leaf plane) over 0–254 mA; then give the helper a per-unit current → light table and refer F to
  the light for many-level waves. Until then, square, pulse and the stepped sweep from 0 mA carry
  no error from it. The November notebook (§4) read 0.995–1.000 on multisines and chirps over the
  same range: repeat the staircase there first, to see whether the curve moves with the setup.
- Below ≈ 0.05 Hz the light falls a few % during long on-phases (§1d: leaf check 0.91–0.95, 2–6°
  lead; staircase up/down 0.3–3.9 %): LED warming or the paper's own fluorescence in the leaf
  channel, to be told apart on a non-fluorescent white target. The paper's F is its photobleaching
  there; a photostable fluorescence reference would give the instrument's own low-frequency floor.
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
