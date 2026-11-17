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

results["runs"] = runs
print(json.dumps(runs, indent=1))
fails = [c for c in results["checks"] if not c[1]]
print(f"\n{len(results['checks']) - len(fails)}/{len(results['checks'])} checks passed")
ser.close()
