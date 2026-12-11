"""Hardware checks of the fast reply baud and of back-to-back repeats (FREQ_RESPONSE_BENCH.md §1b).

Uses the notebook helper (notebooks/ambit_frequency/helper_ambit_frequency.py), which implements the
baud handshake and Ambit.repeat. fmod_hwtest.py covers the 115200 paths.

    python fmod_repeat_bench.py COM3 [baud ...]      (default bauds: 2000000 3000000 4000000)
"""
import _thread
import sys
import threading
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "notebooks" / "ambit_frequency"))
import helper_ambit_frequency as h  # noqa: E402

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM3"
BAUDS = [int(b) for b in sys.argv[2:]] or [2_000_000, 3_000_000, 4_000_000]
results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print(f"  [{'PASS' if cond else 'FAIL'}] {name} {detail}", flush=True)


amb = h.connect(PORT)
ser = amb.ser
check("firmware takes the reply baud", amb.baud == h.FAST_BAUD, f"replies at {amb.baud}")
check("probe refuses a baud above the firmware's limit", not h.frun_baud_ok(ser, h.MAX_REPLY_BAUD + 1))

# 1. per baud: floor, a 3000-row stream at its floor, a stored 1999-row reply, fdump
ramp = np.arange(100) * 2 + 4
square_1999 = (np.arange(1999) % 40 < 20) * 250 + 4
for b in BAUDS:
    print(f"-- {b} baud")
    h.upload_table(ser, ramp)
    fl = h.query_floor(ser, repeats=30, out=h.OUT_STREAM, baud=b)
    h.wake(ser)
    h.flush_input(ser)
    ser.write(h.frun_command(fl - 1, 2, 0, False, 30, h.OUT_STREAM, None, b).encode("ascii"))
    last = h._collect(ser, lambda l: l.startswith("ERROR") or l == "frun end", 10)[-1]
    check(f"{b}: 1 us below the stream floor refused, at 115200", last == f"ERROR frun -20 floor_us={fl}", last)
    head, cols = h.run_table(ser, fl, 100, repeats=30, out=h.OUT_STREAM, baud=b)
    idx = cols.get("idx", np.empty(0))
    check(f"{b}: stream 100 x 30 at its floor {fl} us: every row, in order",
          head["rc"] == 0 and np.array_equal(idx, np.arange(3000)), f"rows {len(idx)} bad {head['bad_lines']}")
    check(f"{b}: stream act_mA == table", np.array_equal(cols["act_mA"], h.actual_ma(ramp[np.arange(3000) % 100])))
    check(f"{b}: stream timing", head["guard_late"] == 0 and head["max_late_us"] < 60
          and head["sink_max_us"] <= head["sink_us"],
          f"max_late {head['max_late_us']} us, rows {head['sink_max_us']}/{head['sink_us']} us, quiet {head['quiet']}")
    h.upload_table(ser, square_1999)
    t0 = time.monotonic()
    head, cols = h.run_table(ser, 1000, 1999, baud=b)
    dt = time.monotonic() - t0 - 1999e-3
    check(f"{b}: stored 1999 rows back", head["rc"] == 0 and len(cols["idx"]) == 1999 and head["reread"] == 0,
          f"reply {dt:.2f} s")
    hd, cl = h.fdump(ser, b)
    check(f"{b}: fdump identical", all(np.array_equal(cl[k], cols[k]) for k in cols))
check("back at 115200 after the fast replies", h.wake(ser) is not None)

# 2. a lost 'G': the device goes back to 115200 by itself, the next run is normal
orig = h._follow_baud


def deaf(ser_, ln):
    m = h.BAUD_RE.fullmatch(ln)
    if m:                                   # switch to the wrong speed: 'G' arrives garbled
        h._partial.pop(id(ser_), None)
        ser_.baudrate = 1_000_000
        ser_.write(b"G")
        h._switched[id(ser_)] = time.monotonic()
        return True
    return orig(ser_, ln)


h._follow_baud = deaf
check("lost handshake detected", not h.link_ok(ser, h.FAST_BAUD))
h._follow_baud = orig
check("device answers at 115200 after a lost handshake", h.wake(ser) is not None)
check("fast link fine again", h.link_ok(ser, h.FAST_BAUD))

# 3. Ambit.repeat in every way
amb.baud = h.FAST_BAUD


def rep_ok(rep, reps, how, label):
    k = len(rep.cols["idx"])
    ok = (rep.how == how and (reps is None or rep.count == reps) and np.array_equal(rep.cols["idx"], np.arange(k))
          and np.array_equal(rep.cols["act_mA"], h.actual_ma(rep.levels[np.arange(k) % rep.n])))
    gaps = np.round(1e3 * rep.gaps_s).astype(int).tolist()
    check(label, ok, f"{rep.count} x {rep.n}, {rep.how}, gaps {gaps} ms, rc {rep.head.get('rc')}")
    return rep


rep_ok(amb.repeat("b_store", h.square(5, 1000, 200), 1000, 5, report=False), 5, "store",
       "repeat: table x R <= 1999 -> one stored run, gapless")
rep = rep_ok(amb.repeat("b_stream", h.square(2, 2000, 1500), 2000, 3, report=False), 3, "stream",
             "repeat: longer, period >= floor -> one stream, gapless")
check("stream: time axis on the grid", np.abs(np.diff(rep.cols["t_us"]) - 2000).max() < 60)
rep = rep_ok(amb.repeat("b_packs", h.sine(10, 1000, 500), 1000, 9, report=False), 9, "store",
             "repeat: faster than a stream -> stored runs of 3 tables")
check("stored runs: 2 gaps below 1 s", len(rep.gaps_s) == 2 and rep.gaps_s.max() < 1.0)
m = rep.mean()
check("mean repetition: one table, act == table", len(m.act) == 500 and np.array_equal(m.cols["act_mA"],
                                                                                      h.actual_ma(rep.levels)))

for label, lv, p in (("stream", h.sine(5, 2000, 100), 2000), ("stored runs", h.chirp(0.2, 100, 1000, 1999)[0], 1000)):
    threading.Timer(6.0, _thread.interrupt_main).start()
    t0 = time.monotonic()
    rep = amb.repeat(f"b_open_{label}", lv, p, 0, report=False)
    check(f"REPEAT 0 ({label}): stops on the interrupt, data kept", rep.head.get("interrupted") and rep.count >= 1
          and time.monotonic() - t0 < 12, f"{rep.count} repetitions, {time.monotonic() - t0:.1f} s")
h.upload_table(ser, [0])
hd, _ = h.run_table(ser, 1000, 1, baud=amb.baud)
check("light off after the interrupts", hd["led_end_mA"] == 0)
amb.close()

n_ok = sum(ok for _, ok in results)
print(f"\n{n_ok}/{len(results)} checks passed")
sys.exit(0 if n_ok == len(results) else 1)
