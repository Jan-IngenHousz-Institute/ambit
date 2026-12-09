"""Hardware acceptance test of fwav / frun / fdump on a connected AMBIT."""
import json
import sys
import time

import numpy as np

import fmod_host as fh

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM14"
results = {}


def check(name, cond, detail=""):
    results.setdefault("checks", []).append((name, bool(cond), detail))
    print(f"  [{'PASS' if cond else 'FAIL'}] {name} {detail}", flush=True)


def verify_run(tag, levels, head, cols, period_us, expect_n=None):
    n = expect_n if expect_n is not None else len(levels)
    exp_ma = fh.actual_ma(levels)[: head["got"]]
    changes = np.flatnonzero(fh.actual_ma(levels)[1:] != fh.actual_ma(levels)[:-1])
    w = cols["w_us"]
    print(f"{tag}: rc={head['rc']} got={head['got']}/{head['n']} quiet={head['quiet']} writes={head['writes']}"
          f" write {head['write_min_us']}..{head['write_max_us']} us guard_late={head['guard_late']}"
          f" max_late={head['max_late_us']} us host {head['host_s']:.1f} s")
    check(f"{tag} rc/got", head["rc"] == 0 and head["got"] == n, f"rc={head['rc']} got={head['got']}")
    check(f"{tag} act_mA == table", np.array_equal(cols["act_mA"], exp_ma))
    check(f"{tag} writes only at level changes",
          np.array_equal(np.flatnonzero(w[:-1] >= 0), changes[changes < head["got"] - 1]))
    if len(changes):
        ww = w[w >= 0]
        check(f"{tag} writes inside [read-out, edge-guard]", ww.min() > 400 and ww.max() < period_us - 100,
              f"w_us {ww.min()}..{ww.max()} (period {period_us})")
    check(f"{tag} no guard/late problems", head["guard_late"] == 0 and head["max_late_us"] < 60,
          f"guard_late={head['guard_late']} max_late={head['max_late_us']}")
    s630 = fh.calc_signal(cols["s_dark"], cols["s_lit"])
    r630 = fh.calc_signal(cols["r_dark"], cols["r_lit"])
    fr = s630 / r630
    return {"rc": head["rc"], "got": head["got"], "quiet": head["quiet"], "write_max_us": head["write_max_us"],
            "guard_late": head["guard_late"], "max_late_us": head["max_late_us"], "host_s": round(head["host_s"], 1),
            "FR_mean": float(np.mean(fr)), "FR_sd_pct": float(100 * np.std(fr) / np.mean(fr)),
            "w_us": [int(w[w >= 0].min()), int(w[w >= 0].max())] if np.any(w >= 0) else None}


ser = fh.open_port(PORT)
m = fh.wake(ser)
print(f"device {m['name']} FW {m['fw']}")

# 1. upload integrity: 1999 random levels, CRC verified inside upload_table
rng = np.random.default_rng(7)
t = time.monotonic()
lv = fh.upload_table(ser, rng.integers(0, 256, fh.MAX_SAMPLES))
check("upload 1999 random levels, CRC match", True, f"{time.monotonic() - t:.1f} s")

# 2. error paths
ser.write(b"fwav,10,5,00\n")                          # non-sequential offset
check("non-sequential chunk refused", fh._collect(ser, lambda l: True, 3)[-1].startswith("ERROR fwav"))
ser.write(b"fwav,10,0,0g\n")                          # bad hex
check("bad hex refused", fh._collect(ser, lambda l: True, 3)[-1].startswith("ERROR fwav"))
ser.write(b"fwav,0,0\n")
fh._collect(ser, lambda l: l.startswith("fwav:"), 3)
ser.write(b"frun,2000\n")
check("frun without table -> -21", fh._collect(ser, lambda l: True, 3)[-1].startswith("ERROR frun -21"))
fh.upload_table(ser, [0, 100, 0])
ser.write(b"frun,500\n")
check("period below minimum -> -20", fh._collect(ser, lambda l: True, 3)[-1].startswith("ERROR frun -20"))

runs = {}
# 3. square 0/255 at 10 Hz, 500 Hz sampling (2 writes per period)
n, period = 1000, 2000
k = np.arange(n)
square = np.where((k // 25) % 2 == 1, 255, 0)
fh.upload_table(ser, square)
head, cols = fh.run_table(ser, period, n=n)
runs["square_10Hz"] = verify_run("square 10 Hz @500 Hz", square, head, cols, period)

# 4. sine 0..255 at 5 Hz, 500 Hz sampling (a write almost every sample)
sine = np.rint(127.5 + 127.5 * np.sin(2 * np.pi * 5 * k * period / 1e6))
fh.upload_table(ser, sine)
head, cols = fh.run_table(ser, period, n=n)
runs["sine_5Hz"] = verify_run("sine 5 Hz @500 Hz", sine, head, cols, period)

# 5. fastest: sine 50 Hz at 750 us (1333 Hz, BUSY band), 1999 samples, writes every sample
n2, p2 = 1999, 750
k2 = np.arange(n2)
sine_fast = np.rint(127.5 + 127.5 * np.sin(2 * np.pi * 50 * k2 * p2 / 1e6))
fh.upload_table(ser, sine_fast)
head, cols = fh.run_table(ser, p2, n=n2)
runs["sine_50Hz_fast"] = verify_run("sine 50 Hz @1333 Hz", sine_fast, head, cols, p2)

# 6. WFI band and type-1 optics (slots 3): square 100 Hz at 1 kHz
p3 = 1000
sq100 = np.where((k // 5) % 2 == 1, 255, 0)
fh.upload_table(ser, sq100)
head, cols = fh.run_table(ser, p3, slots=3, n=n)
check("slots 3 returns 730 columns", "s730" in cols and "r730" in cols)
runs["square_100Hz_slots3"] = verify_run("square 100 Hz @1 kHz slots 3", sq100, head, cols, p3)

# 7. fdump re-prints the same block
head2, cols2 = fh.fdump(ser)
check("fdump identical to frun", all(np.array_equal(cols[c], cols2[c]) for c in cols) and head2["crc"] == head["crc"])

# 8. abort: 1999 samples at 20 ms (40 s), abort after 2 s
slow = np.where((np.arange(1999) // 50) % 2 == 1, 128, 0)
fh.upload_table(ser, slow)
head, cols = fh.run_table(ser, 20000, n=1999, abort_after_s=2.0)
check("abort -> rc -24, partial data kept", head["rc"] == -24 and 50 < head["got"] < 400,
      f"rc={head['rc']} got={head['got']} host {head['host_s']:.1f} s")
check("partial table correct", np.array_equal(cols["act_mA"], fh.actual_ma(slow)[: head["got"]]))
check("device answers after abort", fh.wake(ser) is not None)

# 9. timing: reconstructed time axis on the fixed grid
head, cols = runs_last = fh.run_table(ser, 20000, n=1999, abort_after_s=1.0)
t_us = np.arange(head["got"]) * 20000 + cols["late_us"]
check("fixed grid: late_us bounded", np.abs(cols["late_us"]).max() < 60, f"max |late| {np.abs(cols['late_us']).max()} us")

# 10. persist: a clean run can leave the actinic on at its last level; led_end_mA reads it back
fh.upload_table(ser, [0] * 50 + [200] * 50)
head, cols = fh.run_table(ser, 2000, n=100, persist=True)
check("persist run: header persist=1, LED read back at 200 mA",
      head["persist"] == 1 and head["led_end_mA"] == 200 and head["rc"] == 0, f"{head['led_end_mA']} mA")
fh.upload_table(ser, [100] * 50)                 # next run of a sweep starts at its own first level
head, cols = fh.run_table(ser, 2000, n=50)
check("following run plays its own table, then goes dark", head["rc"] == 0 and head["persist"] == 0
      and head["led_end_mA"] == 100 and np.all(cols["act_mA"] == 100))
check("no diag verbs in this image", "BAD COMMAND" in fh._collect(
    (ser.write(b"tamod,999,0,0,0,0,0\n"), ser)[1], lambda l: "BAD COMMAND" in l or l.startswith("ERROR"), 3)[-1])
time.sleep(0.3)
ser.reset_input_buffer()
n_legacy = len(results["checks"])

# ── Extension: repeat / stream / average / far-red (frun's optional arguments 5..7) ───────────
# Checks 11–15 exercise the new arguments; the 34 checks above are the original test, unchanged.
KEYS_FRUN = ["n", "got", "period_us", "slots", "wdelay_us", "persist", "quiet", "rc", "crc", "led_end_mA"]
KEYS_WRITES = ["writes", "errors", "write_min_us", "write_max_us", "guard_late", "max_late_us"]
CSV6 = "idx,act_mA,late_us,w_us,sun,leaf,s_dark,s_lit,r_dark,r_lit"
CHANNELS = ["sun", "leaf", "s_dark", "s_lit", "r_dark", "r_lit"]
measured = {"wrap_late_us": [], "stream": {}}


def keys_of(ln):
    return [t.split("=", 1)[0] for t in ln.split(":", 1)[1].split()]


def legacy_shape(lines, got):
    """The reply frun gave before the extension: frun:, frun_writes:, CSV header, rows, frun end."""
    return (len(lines) == got + 4 and lines[0].startswith("frun: ") and keys_of(lines[0]) == KEYS_FRUN
            and lines[1].startswith("frun_writes: ") and keys_of(lines[1]) == KEYS_WRITES
            and lines[2] == CSV6 and lines[-1] == "frun end"
            and not any(ln.startswith(("frun_ext", "frun_stream")) for ln in lines))


def ask(cmd, timeout=10):
    """Send one console line, return the last line of its reply (an ERROR or 'frun end')."""
    fh.wake(ser)
    ser.reset_input_buffer()
    ser.write(cmd.encode("ascii"))
    return fh._collect(ser, lambda l: l.startswith("ERROR") or l == "frun end", timeout)[-1]


def fr_seq_us(reps):            # PAM.cpp trig_farred_sequence_us: bench model + 10 %
    m = 2550 + 2470 * (reps - 1)
    return m + m // 10


def fr_reps_model(period_us, write_start_extra_us=0):
    """Largest far-red repeat count whose train + write budget (+ a stream row) fits the period."""
    r = 1
    while r < 255 and fr_seq_us(r + 1) + 300 + write_start_extra_us <= period_us:
        r += 1
    return r


def verify_cycled(tag, levels, head, cols, period_us, reps, w_lo=400):
    """A run that played `levels` `reps` times (or until aborted, reps 0): rows in order,
    act_mA == table[k mod n], writes exactly where the next position's level differs (the wrap
    included), every write inside [w_lo, edge guard], late_us the same at wrap samples."""
    n = len(levels)
    got = head["got"]
    k = np.arange(got)
    ma = fh.actual_ma(levels)
    exp_ma = ma[k % n]
    last = got - 1 if head["rc"] == 0 else got        # an aborted run may still write after its last row
    exp_w = np.flatnonzero(ma[(k + 1) % n][:last] != exp_ma[:last])
    w, late = cols["w_us"], cols["late_us"]
    wrap = (k % n == 0) & (k > 0)
    late_wrap = int(np.abs(late[wrap]).max()) if wrap.any() else None
    late_rest = int(np.abs(late[~wrap]).max())
    ww = w[w >= 0]
    print(f"{tag}: rc={head['rc']} got={got} total={head.get('total')} quiet={head['quiet']} writes={head['writes']}"
          f" w_us {ww.min() if ww.size else '-'}..{ww.max() if ww.size else '-'} guard_late={head['guard_late']}"
          f" max_late={head['max_late_us']} |late| wrap {late_wrap} rest {late_rest} host {head['host_s']:.1f} s")
    check(f"{tag} rows complete and in order", len(cols["idx"]) == got and np.array_equal(cols["idx"], k),
          f"{len(cols['idx'])} rows, got={got}")
    check(f"{tag} act_mA == table[k mod n]", np.array_equal(cols["act_mA"], exp_ma))
    check(f"{tag} writes exactly at level changes, wrap included",
          np.array_equal(np.flatnonzero(w[:last] >= 0), exp_w), f"{exp_w.size} expected")
    if ww.size:
        check(f"{tag} writes inside [{w_lo} us, edge - 100 us]", ww.min() > w_lo and ww.max() < period_us - 100,
              f"w_us {ww.min()}..{ww.max()} (period {period_us})")
    check(f"{tag} guard_late 0, max_late < 60 us", head["guard_late"] == 0 and head["max_late_us"] < 60,
          f"guard_late={head['guard_late']} max_late={head['max_late_us']}")
    if late_wrap is not None:
        measured["wrap_late_us"].append(late_wrap)
        check(f"{tag} late_us unchanged across wraps", late_wrap <= max(late_rest, 10),
              f"|late| at {int(wrap.sum())} wraps <= {late_wrap} us, elsewhere <= {late_rest} us")
    return {"rc": head["rc"], "got": got, "period_us": period_us, "quiet": head["quiet"],
            "guard_late": head["guard_late"], "max_late_us": head["max_late_us"], "late_wrap_us": late_wrap,
            "late_rest_us": late_rest, "w_us": [int(ww.min()), int(ww.max())] if ww.size else None,
            "host_s": round(head["host_s"], 1)}


# 11. the original reply, byte layout unchanged: legacy call, explicit defaults, error strings
lv11 = fh.upload_table(ser, [0, 40] * 5)
raw = []
head, cols = fh.run_table(ser, 2000, n=10, raw_lines=raw)
check("legacy call: reply layout unchanged (keys, CSV header, no new lines)", legacy_shape(raw, head["got"]))
raw = []
head, cols = fh.run_table(ser, 2000, n=10, repeats=1, out=fh.OUT_STORE, farred=False, raw_lines=raw)
check("explicit defaults ,1,0,0: the same layout as the legacy call", legacy_shape(raw, head["got"]),
      raw[0][:40])
check("legacy bad argument: same ERROR line as before",
      ask("frun,-5\n") == "ERROR frun -20 period_us=-5 slots=0 wdelay_us=0 persist=0")
check("legacy period refusal: bare 'ERROR frun -20'", ask("frun,500\n") == "ERROR frun -20")

# 12. REPEAT (stored): a ramp whose wrap is the largest step (254 -> 0 mA), a write after every
# sample, at the fastest period; then a table with no change across the wrap
ramp = fh.upload_table(ser, np.rint(np.linspace(0, 255, 50)))
head, cols = fh.run_table(ser, 750, n=50, repeats=39)
check("repeat store: rc 0, got == n*R, frun_ext repeats/total/rows",
      head["rc"] == 0 and head["got"] == 1950 and head.get("repeats") == 39 and head.get("total") == 1950
      and head.get("rows") == 1950, f"rc={head['rc']} got={head['got']}")
runs["repeat_ramp50x39_750us"] = verify_cycled("ramp 50 x39 @1333 Hz", ramp, head, cols, 750, 39)
check("repeat store: writes count = row writes + the initial set",
      head["writes"] == np.count_nonzero(cols["w_us"] >= 0) + 1, f"writes={head['writes']}")
head2, cols2 = fh.fdump(ser)
check("repeat store: fdump identical", all(np.array_equal(cols[c], cols2[c]) for c in cols)
      and head2.get("total") == 1950)
sq = fh.upload_table(ser, np.where((np.arange(40) // 10) % 2 == 1, 200, 0))   # starts and ends at 0
head, cols = fh.run_table(ser, 2000, n=40, repeats=25)
runs["repeat_square40x25_2ms"] = verify_cycled("square 40 x25 @500 Hz", sq, head, cols, 2000, 25)
check("repeat store: R = 0 refused (store needs an end)", ask("frun,2000,2,0,0,0\n") == "ERROR frun -20")
check("repeat store: n*R > 1999 refused", ask("frun,2000,2,0,0,50\n") == "ERROR frun -20")

# 13. STREAM: > 1999 samples at the shortest accepted period, the refusal 1 us below it, slots 3,
# and an open-ended stream aborted mid-run
ramp100 = fh.upload_table(ser, np.rint(np.linspace(0, 100, 100)))
floor = fh.query_floor(ser, slots=2, repeats=30, out=fh.OUT_STREAM)
head, cols = fh.run_table(ser, floor, n=100, repeats=30, out=fh.OUT_STREAM)
check("stream 3000: streamed, rc 0, got 3000, rows=0 kept", head.get("streamed") and head["rc"] == 0
      and head["got"] == 3000 and head.get("rows") == 0, f"floor {floor} us")
runs["stream_ramp100x30_floor"] = verify_cycled(f"stream 100 x30 @{floor} us", ramp100, head, cols, floor, 30)
check("stream 3000: every row printed within its budget", head["sink_max_us"] <= head["sink_us"],
      f"sink_max_us={head['sink_max_us']} budget sink_us={head['sink_us']}")
measured["stream"]["slots2"] = {"floor_us": floor, "rate_hz": round(1e6 / floor, 1), "sink_us": head["sink_us"],
                                "sink_max_us": head["sink_max_us"], "max_late_us": head["max_late_us"]}
check("stream: 1 us below the floor refused with the floor",
      ask(f"frun,{floor - 1},2,0,0,30,1\n") == f"ERROR frun -20 floor_us={floor}")

floor3 = fh.query_floor(ser, slots=3, repeats=10, out=fh.OUT_STREAM)
head, cols = fh.run_table(ser, floor3, slots=3, n=100, repeats=10, out=fh.OUT_STREAM)
check("stream slots 3: rc 0, 730 columns", head["rc"] == 0 and "s730" in cols and head["got"] == 1000,
      f"floor {floor3} us")
runs["stream_slots3_floor"] = verify_cycled(f"stream slots 3 @{floor3} us", ramp100, head, cols, floor3, 10)
measured["stream"]["slots3"] = {"floor_us": floor3, "rate_hz": round(1e6 / floor3, 1), "sink_us": head["sink_us"],
                                "sink_max_us": head["sink_max_us"], "max_late_us": head["max_late_us"]}

floor0 = fh.query_floor(ser, slots=2, repeats=0, out=fh.OUT_STREAM)
head, cols = fh.run_table(ser, floor0, n=100, repeats=0, out=fh.OUT_STREAM, abort_after_s=4.0)
check("open-ended stream aborted: rc -24, total 0, summary closes it",
      head["rc"] == -24 and head.get("total") == 0 and head.get("rows") == 0 and head["got"] > 100,
      f"got={head['got']} floor {floor0} us")
runs["stream_open_aborted"] = verify_cycled(f"open stream @{floor0} us, aborted", ramp100, head, cols, floor0, 0)
measured["stream"]["open"] = {"floor_us": floor0, "rate_hz": round(1e6 / floor0, 1), "got": head["got"],
                              "sink_max_us": head["sink_max_us"], "max_late_us": head["max_late_us"]}
check("device answers after the aborted stream", fh.wake(ser) is not None)

# 14. AVERAGE: > 1999 samples fast; the same table stored and streamed around it agrees per position
# (drift removed); an open-ended average aborted keeps consistent counts
sq100 = fh.upload_table(ser, np.where((np.arange(100) // 10) % 2 == 1, 40, 0))
head, cols = fh.run_table(ser, 1000, n=100, repeats=50, out=fh.OUT_AVERAGE)
check("average 5000 @1 kHz: rc 0, 100 rows, every count 50",
      head["rc"] == 0 and head["got"] == 5000 and len(cols["pos"]) == 100 and np.all(cols["count"] == 50))
check("average: act_mA per position == table", np.array_equal(cols["act_mA"], fh.actual_ma(sq100)))
check("average: guard_late 0, max_late < 60 us", head["guard_late"] == 0 and head["max_late_us"] < 60,
      f"max_late={head['max_late_us']}")
head2, cols2 = fh.fdump(ser)
check("average: fdump identical", all(np.array_equal(cols[c], cols2[c]) for c in cols))

tab20 = fh.upload_table(ser, [0] * 10 + [40] * 10)
R = 60
pa = fh.query_floor(ser, slots=2, repeats=R, out=fh.OUT_STREAM)
hs1, cs1 = fh.run_table(ser, pa, n=20, repeats=R, out=fh.OUT_STREAM)
ha, ca = fh.run_table(ser, pa, n=20, repeats=R, out=fh.OUT_AVERAGE)
ht, ct = fh.run_table(ser, pa, n=20, repeats=R)
hs2, cs2 = fh.run_table(ser, pa, n=20, repeats=R, out=fh.OUT_STREAM)
ok_runs = all(h["rc"] == 0 and h["got"] == 20 * R for h in (hs1, ha, ht, hs2)) and np.all(ca["count"] == R)
check("average vs stored vs streamed: four clean runs (S, A, T, S), counts == R", ok_runs)
# Per position, the average's mean against a stored run of the same table and period, and against
# the mean of the two streams around it. Separate runs drift by more than a 60-repeat mean's noise
# (bench, 2026-12-09: 0.1–6 counts per channel between consecutive runs, whatever the mode order)
# and the lit positions drift a little differently from the dark ones, so one offset per channel
# and actinic level is removed and reported (it must stay tiny); the per-position shape — what the
# average's bookkeeping decides — must then agree within noise.
#  - vs the stored run (the core sleeps between samples in both): at every position.
#  - vs the streams: at every position except the first sample after an actinic step. There a
#    stream reads slightly differently (bench 2026-12-09, three S/A pairs: leaf −1.7/−2.0 counts,
#    s_lit −1.2 counts at the two step positions, |z| 6–8, the same in every pair; stored vs
#    averaged shows nothing there): a stream keeps the core busy printing through the first
#    ≈ 5 ms after the write, an average or a stored run sleeps. That offset is reported and
#    must stay < 0.01 % of the level.
# The same comparison with the average shifted by one position shows the test would catch a
# slipped position.
mean_a = fh.average_means(ca)
levels20 = fh.actual_ma(tab20)
step = levels20 != np.roll(levels20, 1)            # first sample after a level change (wrap incl.)


def band_z(d, se, use=None):
    """d / se per position after removing d's mean (over `use`) within each actinic level."""
    use = np.ones(20, bool) if use is None else use
    z, offs_ = np.empty(20), {}
    for lv in np.unique(levels20):
        band = levels20 == lv
        offs_[lv] = d[band & use].mean()
        z[band] = (d[band] - offs_[lv]) / (se[band] * np.sqrt(1 - 1 / (band & use).sum()))
    return z, offs_


def per_pos(cols, c):
    pos = cols["idx"] % 20
    return (np.array([cols[c][pos == p].mean() for p in range(20)]),
            np.array([cols[c][pos == p].var(ddof=1) for p in range(20)]))


zt, zs, zshift, offs, step_d = {}, {}, {}, {}, {}
for c in CHANNELS:
    (m1, v1), (m2, v2), (mt, vt) = per_pos(cs1, c), per_pos(cs2, c), per_pos(ct, c)
    sd = np.maximum(np.sqrt((v1 + v2 + vt) / 3), 0.5)
    zt[c], o = band_z(mean_a[c] - mt, sd * np.sqrt(2 / R))
    offs.update({f"{c}@{lv}mA": round(float(100 * v / mt[levels20 == lv].mean()), 4) for lv, v in o.items()})
    m_s = (m1 + m2) / 2
    se_s = sd * np.sqrt(1 / R + 1 / (2 * R))
    zs[c], o_s = band_z(mean_a[c] - m_s, se_s, use=~step)
    d_step = (mean_a[c] - m_s) - np.array([o_s[v] for v in levels20])
    step_d[c] = {int(p): round(float(d_step[p]), 2) for p in np.flatnonzero(step)}
    zshift[c], _ = band_z(np.roll(mean_a[c], 1) - mt, sd * np.sqrt(2 / R))
zt_all = np.concatenate([zt[c] for c in CHANNELS])
zs_all = np.concatenate([zs[c][~step] for c in CHANNELS])
check("average per position == stored run, every position (one offset per channel and level)",
      np.abs(zt_all).max() < 5, f"max |z| {np.abs(zt_all).max():.2f}, rms {np.sqrt(np.mean(zt_all ** 2)):.2f} "
      f"over {zt_all.size}")
check("  ...and the offsets are run-to-run drift only (< 0.1 % of the level)",
      max(abs(v) for v in offs.values()) < 0.1, f"largest {max(offs.values(), key=abs):+.4f} %")
check("average per position == streams, away from the actinic steps",
      np.abs(zs_all).max() < 5, f"max |z| {np.abs(zs_all).max():.2f}, rms {np.sqrt(np.mean(zs_all ** 2)):.2f} "
      f"over {zs_all.size}")
step_pct = max(abs(v) / mean_a[c].mean() * 100 for c in CHANNELS for v in step_d[c].values())
check("  ...first sample after a step: the stream's offset < 0.01 % of the level", step_pct < 0.01,
      f"avg - stream at positions {list(step_d['leaf'])}: leaf {list(step_d['leaf'].values())}, "
      f"s_lit {list(step_d['s_lit'].values())} counts (largest {step_pct:.4f} %)")
sens = min(np.abs(zshift[c]).max() for c in ("s_dark", "s_lit", "r_dark", "r_lit"))
check("  ...and the comparison would catch a one-position slip (|z| > 10)", sens > 10, f"min max|z| {sens:.0f}")
runs["average_vs_store_stream"] = {
    "period_us": pa, "R": R, "offsets_pct": offs,
    "vs_store_max_abs_z": {c: round(float(np.abs(zt[c]).max()), 2) for c in CHANNELS},
    "vs_stream_max_abs_z_off_step": {c: round(float(np.abs(zs[c][~step]).max()), 2) for c in CHANNELS},
    "stream_step_offset_counts": step_d,
    "shift1_max_abs_z": {c: round(float(np.abs(zshift[c]).max()), 1) for c in CHANNELS}}

head, cols = fh.run_table(ser, 2000, n=20, repeats=0, out=fh.OUT_AVERAGE, abort_after_s=2.0)
g = head["got"]
exp_cnt = g // 20 + (np.arange(20) < g % 20)
check("open-ended average aborted: rc -24, counts sum to got, one per pass",
      head["rc"] == -24 and g > 100 and np.array_equal(cols["count"], exp_cnt), f"got={g}")
check("device answers after the aborted average", fh.wake(ser) is not None)

# 15. FAR-RED: refused without the third slot; at its floor stored and streamed with no lost edge
# (a lost edge ends the run with -4); repeats maximised for the period; an abort during a long
# train; an ordinary run afterwards
fr_tab = fh.upload_table(ser, np.where((np.arange(100) // 10) % 2 == 1, 40, 0))
check("far-red with slots 2 refused", ask("frun,5000,2,0,0,1,0,1\n") == "ERROR frun -20")
ffl = fh.query_floor(ser, slots=3, repeats=19, out=fh.OUT_STORE, farred=True)
check("far-red store floor = one train (+10 %) + write budget", ffl == fr_seq_us(1) + 300, f"{ffl} us")
head, cols = fh.run_table(ser, ffl, slots=3, n=100, repeats=19, farred=True)
check("far-red store at its floor: rc 0, every edge (1900), fr_reps 1",
      head["rc"] == 0 and head["got"] == 1900 and head.get("farred") == 1 and head.get("fr_reps") == 1
      and head.get("fr_train_us") == 2550, f"rc={head['rc']} got={head['got']}")
check("far-red: fr_on = 6 slots x reps x 200 us / period",
      abs(head.get("fr_on", -1) - 6 * 200 * head["fr_reps"] / ffl) < 1e-4, f"fr_on={head.get('fr_on')}")
runs["farred_store_floor"] = verify_cycled(f"far-red store @{ffl} us", fr_tab, head, cols, ffl, 19,
                                           w_lo=fr_seq_us(1))
fsf = fh.query_floor(ser, slots=3, repeats=4, out=fh.OUT_STREAM, farred=True)
head, cols = fh.run_table(ser, fsf, slots=3, n=100, repeats=4, out=fh.OUT_STREAM, farred=True)
check("far-red stream at its floor: rc 0, every edge (400)", head["rc"] == 0 and head["got"] == 400
      and fsf == fr_seq_us(1) + 300 + head["sink_us"], f"floor {fsf} us, sink_us {head['sink_us']}")
runs["farred_stream_floor"] = verify_cycled(f"far-red stream @{fsf} us", fr_tab, head, cols, fsf, 4,
                                            w_lo=fr_seq_us(1))
check("far-red stream: rows within budget", head["sink_max_us"] <= head["sink_us"],
      f"sink_max_us={head['sink_max_us']}")
measured["stream"]["farred"] = {"floor_us": fsf, "rate_hz": round(1e6 / fsf, 1), "sink_max_us": head["sink_max_us"],
                                "max_late_us": head["max_late_us"]}
fr_runs = {}
fh.upload_table(ser, [0, 40, 0, 40])
for per in (20000, 100000, 1000000):
    head, cols = fh.run_table(ser, per, slots=3, n=4, repeats=1, farred=True)
    fr_runs[per] = (head["rc"], head["got"], head.get("fr_reps"), head.get("fr_train_us"), head.get("fr_on"),
                    head["max_late_us"], head["guard_late"])
    check(f"far-red @{per} us: repeats maximised ({fr_reps_model(per)}), rc 0, writes after the train",
          head["rc"] == 0 and head.get("fr_reps") == fr_reps_model(per) and head["guard_late"] == 0
          and np.all(cols["w_us"][cols["w_us"] >= 0] > fr_seq_us(head["fr_reps"])),
          f"fr_reps={head.get('fr_reps')} train {head.get('fr_train_us')} us fr_on={head.get('fr_on')}")
runs["farred_reps"] = fr_runs
fh.upload_table(ser, [0, 40] * 10)
head, cols = fh.run_table(ser, 100000, slots=3, n=20, repeats=0, out=fh.OUT_AVERAGE, farred=True,
                          abort_after_s=2.0)
check("far-red open-ended average at 100 ms aborted: rc -24, counts consistent",
      head["rc"] == -24 and head["got"] > 5 and int(cols["count"].sum()) == head["got"], f"got={head['got']}")
head, cols = fh.run_table(ser, 1000, slots=3, n=20)
check("ordinary slots-3 run after far-red: legacy reply, rc 0, max_late < 60",
      head["rc"] == 0 and head["got"] == 20 and "repeats" not in head and head["max_late_us"] < 60)

measured["wrap_late_max_us"] = max(measured["wrap_late_us"]) if measured["wrap_late_us"] else None
measured["transfer"] = dict(fh.stats)
results["measured"] = measured
print("measured:", json.dumps(measured))
print(f"transfer: {fh.stats['bad_lines']} broken lines, {fh.stats['rereads']} stored replies re-read with fdump")
print(f"original checks: {sum(c[1] for c in results['checks'][:n_legacy])}/{n_legacy}")

results["runs"] = runs
print(json.dumps(runs, indent=1))
fails = [c for c in results["checks"] if not c[1]]
print(f"\n{len(results['checks']) - len(fails)}/{len(results['checks'])} checks passed")
ser.close()
