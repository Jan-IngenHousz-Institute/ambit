"""Offline checks of the plan → run → analyse layer (FREQ_RESPONSE_BENCH.md §1c), no AMBIT needed:
table properties over many requests, refusals, and every live view / analysis on synthetic runs.

    python fmod_plans_offline.py          (exits non-zero on the first failure)
"""
import sys
import warnings
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "notebooks" / "ambit_frequency"))
import helper_ambit_frequency as h  # noqa: E402

warnings.simplefilter("error")          # any warning is a failure here
warnings.filterwarnings("ignore", message=".*non-interactive.*")
rng = np.random.default_rng(1)

# ── 1. table properties ────────────────────────────────────────────────────────────────────
bad, n = [], 0
for f in np.unique(np.round(np.logspace(-1.5, 2.3, 400), 4)):
    for duty in (0.5, 0.2, 0.25, 0.1, 0.33):
        for R in (0, 1, 7, 60, 600):
            try:
                p = h.plan_square(f, 0, 254, R, duty=duty)
            except ValueError:
                continue
            n += 1
            lv = p.levels
            on = int(np.sum(lv == p.hi))
            if len(lv) != p.spp or on != round(p.duty * p.spp) or abs(p.f / f - 1) > h.F_TOL or \
                    abs(1e6 / (p.spp * p.period_us) - p.f) > 1e-9 * p.f or p.period_us < 900 or p.spp < h.MIN_SPP_TONE or \
                    (R and p.way == "store" and p.spp * R > h.MAX_SAMPLES) or (p.way == "store" and not R):
                bad.append(("square", f, duty, R, p.spp, p.period_us, p.f, p.way))
            if abs(p.duty - duty) > h.DUTY_TOL and not any("plays as" in x for x in p.notes):
                bad.append(("duty", f, duty, R, p.duty))
        for R in (0, 1, 30, 600):
            try:
                p = h.plan_sine(f, 4, 250, R)
            except ValueError:
                continue
            n += 1
            if p.spp < 8 or len(p.levels) != p.spp or abs(p.f / f - 1) > h.F_TOL or p.period_us < 900:
                bad.append(("sine", f, R, p.spp, p.period_us))
print(f"periodic plans checked: {n}, bad: {len(bad)}", bad[:5])
assert not bad, bad[:5]

for args in ((0.5, 50, 15), (0.1, 20, 0), (2, 200, 1), (1, 100, 3), (0.05, 5, 0)):
    p = h.plan_multisine(args[0], args[1], 0, 254, args[2])
    T = p.n * p.period_us / 1e6
    cyc = p.tones * T
    assert np.allclose(cyc, np.round(cyc)) and np.all(np.round(cyc) % 2 == 1), p
    assert p.tones[-1] <= args[1] * (1 + 1e-9) and p.n / p.bins[-1] >= h.MIN_SPP_TONE
    print(f"multisine {args}: {len(p.tones)} tones {np.round(p.tones, 3).tolist()} @ {p.fs:.0f} Hz, {p.way}")
for args in ((0.5, 50, "log", "sine", 10), (0.2, 100, "log", "sine", 0), (0.5, 20, "quadratic", "square", 3),
             (50, 0.5, "linear", "sine", 1), (1, 80, "linear", "sine", 0)):
    try:
        p = h.plan_chirp(args[0], args[1], 0, 254, args[4], kind=args[2], shape=args[3])
        print(f"chirp {args}: {p.n} x {p.period_us} us = {p.event_s:.2f} s, {p.way}; notes {p.notes}")
    except ValueError as e:
        print(f"chirp {args}: ValueError {e}")
for bad_args in (dict(offset_ma=0, amplitude_ma=300), dict(offset_ma=-1, amplitude_ma=10), dict(offset_ma=100, amplitude_ma=0)):
    try:
        h.plan_sine(1, repeat=1, **bad_args)
        raise AssertionError(f"no error for {bad_args}")
    except ValueError as e:
        print("ok, refused:", e)
try:
    h.plan_sine(500, 0, 254, 1)
    raise AssertionError("500 Hz sine planned")
except ValueError as e:
    print("ok, refused:", e)


# ── 2. synthetic measurements through live views and analysis ─────────────────────────────
def fake(plan, count, g=0.02, phase_deg=-170.0, interrupted=False):
    n = plan.n
    k = np.arange(n * count)
    act = np.tile(plan.levels, count).astype(float)
    t = k * plan.period_us / 1e6
    m = (act - act.mean()) / act.mean()
    # F follows the light's modulation with gain g, delayed by the phase at the fundamental (rough)
    lag = np.roll(m, int(round(-phase_deg / 360 * (plan.spp or n))))
    F = 0.025 * (1 + g * lag) * (1 + 0.003 * rng.standard_normal(len(k)))
    r_lit = 6000 + 20 * rng.standard_normal(len(k))
    r_dark = np.full(len(k), 200.0)
    s_dark = 150 + 0.3 * act
    s630 = F * (r_lit - r_dark + 250 + 98)
    s_lit = s630 + s_dark - 348 + s_dark * 0.006
    cols = {"idx": k, "late_us": rng.integers(0, 6, len(k)), "w_us": np.where(np.diff(np.append(act, act[0])) != 0, 720, -1),
            "act_mA": act.astype(np.int64), "sun": np.zeros(len(k), np.int64), "leaf": (500 + 10 * act).astype(np.int64),
            "s_dark": np.rint(s_dark).astype(np.int64), "s_lit": np.rint(s_lit).astype(np.int64),
            "r_dark": np.rint(r_dark).astype(np.int64), "r_lit": np.rint(r_lit).astype(np.int64)}
    cols["t_us"] = cols["idx"] * plan.period_us + cols["late_us"]
    head = {"rc": -24 if interrupted else 0, "interrupted": interrupted, "writes": 0}
    rep = h.Repeats(plan.name, plan.levels, plan.period_us, cols, head, dict(plan.meta), how=plan.way,
                    planned=plan.repeat)
    rep.plan = plan
    return rep


plans = [h.plan_square(2, 0, 254, 60), h.plan_square(1, 10, 200, 0, duty=0.2), h.plan_sine(10, 0, 254, 300),
         h.plan_multisine(0.5, 50, 0, 254, 15), h.plan_chirp(0.5, 50, 0, 254, 10, kind="log"),
         h.plan_chirp(0.5, 50, 0, 254, 3, kind="linear"), h.plan_chirp(0.5, 20, 0, 254, 3, kind="quadratic", shape="square")]
for p in plans:
    count = max(3, p.repeat // 3) if p.repeat else 50
    rep = fake(p, count, interrupted=not p.repeat)
    view = h.live_view(p)
    view.handle = type('H', (), {'update': lambda self, fig: None})()
    view(rep)
    res = h.analyse(rep)
    if p.wave in h.PERIODIC:
        leaf = res["channels"]["leaf (dark)"]
        assert abs(leaf["gain"] - 1) < 0.01 and abs(leaf["phase_deg"]) < 1, leaf
        print(f"  -> {p.wave}: F gain {res['channels']['F']['gain']:.4f} ± {res['channels']['F']['gain_se']:.4f}, "
              f"leaf gain {leaf['gain']:.4f} @ {leaf['phase_deg']:+.3f}°")
    elif p.wave == "multisine":
        assert np.allclose(np.abs(res["H_leaf"]), 1, atol=0.01), np.abs(res["H_leaf"])
        print(f"  -> multisine: leaf |H| {np.abs(res['H_leaf']).min():.4f}–{np.abs(res['H_leaf']).max():.4f}")
    else:                                   # every bin, the lowest too (the table's own slope)
        assert np.allclose(np.abs(res["H_leaf"]), 1, atol=0.01), np.abs(res["H_leaf"])
        assert np.abs(np.angle(res["H_leaf"], deg=True)).max() < 0.5, np.angle(res["H_leaf"], deg=True)
        print(f"  -> chirp: {len(res['f'])} bins, leaf |H| {np.abs(res['H_leaf']).min():.4f}–{np.abs(res['H_leaf']).max():.4f}")

sp = h.plan_sweep([0.5, 1, 2, 5, 10, 20, 50, 100], 0, 254, repeat=2)
print(sp)
sweeps = [[(p.f, 0.03 + 0.001 * rng.standard_normal(), 178 + rng.standard_normal() * 3, 1.0, 0.5) for p in sp.points]
          for _ in range(3)]
import matplotlib.pyplot as plt  # noqa: E402
fig = plt.figure()
for i in range(3):
    h.draw_bode(fig, sweeps[:i], sweeps[i][:4], "test")
res = h.analyse(h.SweepResult(sp, sweeps, {}, False))

# ── 3. rows lost in transfer: only whole repetitions are folded ──────────────────────────────
lv = h.snap_ma(np.r_[np.zeros(5), np.full(5, 200)]).astype(int)       # n = 10
n = len(lv)


def rows(idx, act=None):
    idx = np.asarray(idx)
    return {"idx": idx, "act_mA": h.actual_ma(lv[idx % n]) if act is None else np.asarray(act), "leaf": idx * 1}


full = np.arange(1007)
cases = [(full, 0, []), (np.r_[0:23, 26:1007], 3, [2]),          # a hole inside repetition 2
         (np.r_[0:18, 21:1007], 3, [1, 2]),                       # across a boundary
         (np.r_[0:30, 32:1007], 2, [2, 3]),                       # right after a whole one: the row before is suspect
         (np.r_[3:1007], 3, [0])]                                 # the first rows
for idx, lost, dropped in cases:
    c, l, d = h._whole_repetitions(rows(idx), lv)
    assert (l, d) == (lost, dropped), (idx[:5], l, d)
    assert all(np.array_equal(c["idx"][i * n:(i + 1) * n] % n, np.arange(n)) for i in range(len(c["idx"]) // n))
r = rows(full)
r["act_mA"] = r["act_mA"].copy()
r["act_mA"][33] = 4                                               # a glued row: idx of one, values of another
assert h._whole_repetitions(r, lv)[1:] == (1, [3])
k = full.copy()
k[40] = 404040                                                     # merged digits
c, l, d = h._whole_repetitions(rows(k, h.actual_ma(lv[full % n])), lv)
assert d == [3, 4] and np.all(np.diff(c["idx"]) > 0)
assert h._whole_repetitions(rows(full, np.full(1007, 100)), lv)[2] == []   # light off the table: not a transfer fault
k = np.r_[0:595, 597:620, 597:601, 625:1007]                       # a burst handed over out of order (bench 2026-12-11)
c, l, d = h._whole_repetitions(rows(k), lv)
assert np.all(np.diff(c["idx"]) > 0) and d == [59, 61, 62] and l == 8, (l, d)   # 60 arrived whole, in order
assert all(np.array_equal(c["idx"][i * n:(i + 1) * n] % n, np.arange(n)) for i in range(len(c["idx"]) // n))
idx = np.r_[0:23, 26:57]
rep = h.Repeats("t", lv, 1000, rows(idx) | {"t_us": idx * 1000, "late_us": np.zeros(len(idx), int)},
                {"got": 57}, {}, "stream", 0)
assert rep.count == 4 and rep.lost == 3 and rep.dropped == [2] and rep.run.t[20] == 0.030
assert np.array_equal(rep.stack("act_mA"), np.tile(h.actual_ma(lv), (4, 1)).astype(float))
print("lost-row checks passed")

# ── 4. chirp analysis band: a linear chirp starts higher, a log one keeps its span ───────────
for args, lo in (((0.5, 50, "log"), 0.75), ((0.5, 50, "linear"), 1.465), ((50, 0.5, "linear"), 1.465),
                 ((0.5, 20, "quadratic"), 0.75)):
    b = h.plan_chirp(args[0], args[1], 0, 254, 10, kind=args[2]).analysis_band
    assert abs(b[0] - lo) < 0.01, (args, b)

# ── 5. the edges: Nyquist, few periods ───────────────────────────────────────────────────────
top = h.plan_square(1e6 / (4 * 900), 0, 254, 7)             # the highest square: 4 samples per period
assert top.spp == 4, top
try:
    h.plan_square(1e6 / (3 * 900), 0, 254, 7)               # above it: nudged down onto ≥ 4 or refused
except ValueError:
    pass
else:
    assert h.plan_square(1e6 / (3 * 900), 0, 254, 7).spp >= 4
rep = fake(top, 600)
li = h.lockin(rep.run, top.f, h.dark(rep.run, "leaf"), (1, 2, 3), zoh=False)
assert abs(li[1]["gain_rel"] - 1) < 1e-3 and abs(li[1]["phase_deg"]) < 0.05, li[1]
assert np.isnan(li[2]["gain_rel"]) and np.isnan(li[3]["gain_rel"]), li    # 2f, 3f ≥ fs/2: not fitted
try:
    h.lockin(rep.run, 2 * top.f, h.dark(rep.run, "leaf"))      # f at fs/2: no phase there
except ValueError:
    pass
else:
    raise AssertionError("a lock-in at half the sampling rate must refuse")
for f, periods in ((0.01, 3), (0.2, 3), (2, 3)):             # the light gets the response's drift term
    p = h.plan_square(f, 0, 254, periods, duty=0.2)             # (the harmonics not fitted lean on it)
    rep = fake(p, periods)
    li = h.lockin(rep.run, p.f, h.dark(rep.run, "leaf"), (1,), zoh=False)[1]
    assert abs(li["gain_rel"] - 1) < 2e-3 and abs(li["phase_deg"]) < 0.05, (f, li)
for a in ((1e-5, 1e-3), (1e-4, 1e-2), (1e-3, 0.1)):         # the slowest chirps: ≤ 60 s per sample
    p = h.plan_chirp(*a, 0, 254, 0)
    b = p.analysis_band
    assert h.MIN_PERIOD_US <= p.period_us <= h.MAX_PERIOD_US and p.n <= h.MAX_SAMPLES and b[0] < b[1], (a, p.period_us, b)
try:
    h.plan_chirp(1e-7, 1e-5, 0, 254, 0)                       # a band below what one table can resolve
except ValueError:
    pass
else:
    raise AssertionError("a chirp with nothing to analyse must refuse")
print("edge checks passed")
print("all offline checks passed")
