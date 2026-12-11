"""Every waveform at the lowest and the highest frequency its plan can play gapless, SOAK_S seconds each
(FREQ_RESPONSE_BENCH.md §1d). "Highest" comes from the planner and the AMBIT's own limits (a
bisection); "lowest" is the lowest that still gives three whole events in SOAK_S (the planner itself
goes down to 60 s per sample). Each case is planned, played without a live view, stopped by a
KeyboardInterrupt after SOAK_S (the ■ path; the low sweep runs one whole sweep instead) and analysed;
the figures and every case's raw rows (<case>.npz: the table, the sample period and each column; a
sweep's points as <case>_<f>Hz.npz) go to <out_dir>.

    python fmod_edges.py <out_dir> [soak_s=305] [port=COM3] [case,case,…]
    python fmod_edges.py --dry          (print the plans with the offline 2 Mbaud limits; no AMBIT)
"""
import _thread
import math
import sys
import threading
import time
import traceback
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "notebooks" / "ambit_frequency"))
import helper_ambit_frequency as h  # noqa: E402

DRY = sys.argv[1] == "--dry"
OUT = Path(sys.argv[1])
if not DRY:
    OUT.mkdir(parents=True, exist_ok=True)
SOAK_S = float(sys.argv[2]) if len(sys.argv) > 2 else 305
PORT = sys.argv[3] if len(sys.argv) > 3 else "COM3"
ONLY = set(sys.argv[4].split(",")) if len(sys.argv) > 4 else None
OFFSET_MA, AMPLITUDE_MA = 0, 254


def highest(make, lo, hi):
    """Highest frequency whose plan plays gapless (planning only: no traffic once the limits are cached)."""
    def ok(f):
        try:
            return make(f).way != "packs"
        except ValueError:
            return False
    if not ok(lo):
        raise ValueError(f"nothing gapless at {lo} Hz")
    for _ in range(50):
        m = (lo * hi) ** 0.5
        lo, hi = (m, hi) if ok(m) else (lo, m)
    return lo * (1 - 1e-6)


def cases(amb):
    sq = lambda f, **k: h.plan_square(f, OFFSET_MA, AMPLITUDE_MA, 0, amb=amb, **k)  # noqa: E731
    sn = lambda f: h.plan_sine(f, OFFSET_MA, AMPLITUDE_MA, 0, amb=amb)  # noqa: E731
    ms = lambda lo, hi: h.plan_multisine(lo, hi, OFFSET_MA, AMPLITUDE_MA, 0, amb=amb)  # noqa: E731
    ch = lambda a, b, shape="sine": h.plan_chirp(a, b, OFFSET_MA, AMPLITUDE_MA, 0, kind="log", shape=shape,  # noqa: E731
                                                 amb=amb)
    sweep_top = highest(lambda f: h.plan_square(f, OFFSET_MA, AMPLITUDE_MA, 7, amb=amb), 1, 5000)
    return [
        ("square_low", lambda: sq(0.01)),
        ("square_high", lambda: sq(highest(sq, 1, 5000))),
        ("pulse_low", lambda: sq(0.01, duty=0.2)),
        ("pulse_high", lambda: sq(highest(lambda f: sq(f, duty=0.2), 1, 5000), duty=0.2)),
        ("sine_low", lambda: sn(0.01)),
        ("sine_high", lambda: sn(highest(sn, 1, 5000))),
        ("multisine_low", lambda: ms(0.01, 4)),
        ("multisine_high", lambda: ms(1, highest(lambda f: ms(1, f), 30, 5000))),
        ("chirp_low", lambda: ch(0.02, 2)),
        ("chirp_high", lambda: ch(1, highest(lambda f: ch(1, f), 10, 5000))),
        ("chirp_square_high", lambda: ch(1, highest(lambda f: ch(1, f, "square"), 10, 5000), "square")),
        ("sweep_low", lambda: h.plan_sweep([0.02, 0.05, 0.1], OFFSET_MA, AMPLITUDE_MA, repeat=1, periods=3,
                                           settle=1, amb=amb)),
        ("sweep_high", lambda: h.plan_sweep([50, 100, 150, 200, math.floor(sweep_top * 100) / 100], OFFSET_MA, AMPLITUDE_MA,
                                            repeat=0, amb=amb)),
    ]


current = ["setup"]
shown = [0]


def save_figures(*args, **kwargs):            # analyse() ends with plt.show(): keep the figures as files
    for num in plt.get_fignums():
        plt.figure(num).savefig(OUT / f"{current[0]}_{shown[0]}.png", dpi=80)
        shown[0] += 1
    plt.close("all")


plt.show = save_figures


def play(amb, plan, secs):
    """amb.run(plan) stopped by an interrupt after secs (the timer is disarmed before anything else)."""
    armed = threading.Event()
    armed.set()

    def fire():
        if armed.is_set():
            _thread.interrupt_main()

    t = threading.Timer(secs, fire)
    t.start()
    try:
        return amb.run(plan, live=False)
    finally:
        armed.clear()
        t.cancel()


def save_raw(name, res):
    """The rows as measured (whole repetitions), enough to plan → analyse again offline."""
    reps = {f"{name}_{f:g}Hz": r for f, r in res.reps.items()} if isinstance(res, h.SweepResult) else {name: res}
    for key, r in reps.items():
        np.savez_compressed(OUT / f"{key}.npz", levels=np.asarray(r.levels), period_us=r.period_us,
                            **{c: np.asarray(v) for c, v in r.cols.items()})


def ref_check(res):
    """F against both light references (periodic waves). The analysis takes the light as held for
    a whole sample (zero-order hold, right for a target slower than a sample); a target that follows
    the light at once (the paper's crosstalk) is read at the sample instant instead. The two differ by
    360·f·(T/2 − w) degrees and 1/sinc(f·T) in gain: only at a few samples per period does it matter."""
    if isinstance(res, h.SweepResult) or res.plan.wave not in h.PERIODIC or not res.count:
        return
    p = res.plan
    whole = h._part(res.run, 0, res.count * res.n)
    z = h.lockin(whole, p.f, whole.F, (1,), zoh=True)[1]
    s_ = h.lockin(whole, p.f, whole.F, (1,), zoh=False)[1]
    d = 360 * p.f * (whole.T / 2 - whole.w_s)
    print(f"reference check @ {p.f:.4g} Hz ({p.spp} samples per period, write {1e6 * whole.w_s:.0f} µs after the edge): "
          f"F zoh {z['gain_rel']:.5f} @ {z['phase_deg']:+.1f}°, sampled {s_['gain_rel']:.5f} @ {s_['phase_deg']:+.1f}° "
          f"(the two differ by {d:.1f}° and ×{1 / np.sinc(p.f * whole.T):.3f})", flush=True)


if DRY:
    for name, make in cases(None):
        print(f"\n===== {name} =====")
        print(make())
    sys.exit(0)

amb = h.connect(PORT)
summary = []
t_all = time.monotonic()
for name, make in cases(amb):
    if ONLY and name not in ONLY:
        continue
    current[0], shown[0] = name, 0
    print(f"\n===== {name} =====", flush=True)
    try:
        plan = make()
        print(plan, flush=True)
        open_ended = (plan.repeat == 0)
        t0 = time.monotonic()
        res = play(amb, plan, SOAK_S if open_ended else 3 * SOAK_S)
        dt = time.monotonic() - t0
        print(f"played {dt:.0f} s", flush=True)
        save_raw(name, res)
        out = h.analyse(res)
        ref_check(res)
        summary.append((name, dt, "ok"))
    except KeyboardInterrupt:
        print(f"{name}: a stray interrupt after the run; going on", flush=True)
        summary.append((name, time.monotonic() - t0, "stray interrupt"))
    except Exception as e:  # noqa: BLE001 — one case failing must not stop the others
        traceback.print_exc()
        summary.append((name, 0, f"{type(e).__name__}: {e}"))
        try:
            amb.lights_off()
        except Exception:  # noqa: BLE001
            pass
amb.lights_off()
amb.close()
print(f"\n===== summary ({time.monotonic() - t_all:.0f} s) =====")
for name, dt, st in summary:
    print(f"  {name:18s} {dt:5.0f} s  {st}")
