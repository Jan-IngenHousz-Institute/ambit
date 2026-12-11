"""Static curve of what the channels see against the LED current (FREQ_RESPONSE_BENCH.md §1d): a slow
staircase 0, 4 … 254 … 4 mA, each level held HOLD samples, REPEAT times; per level the median of the
last 3 samples of the hold, every channel (CSV). Then the gain the leaf check would read for a sine
and a multisine if the leaf channel's curve were all there is (two-level waves from 0 mA read 1
whatever the curve).

    python fmod_ledcurve.py <out.csv> [port=COM3]
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "notebooks" / "ambit_frequency"))
import helper_ambit_frequency as h  # noqa: E402

OUT = Path(sys.argv[1])
PORT = sys.argv[2] if len(sys.argv) > 2 else "COM3"
HOLD, PERIOD_US, REPEAT = 7, 20000, 2               # 252 steps × 7 = 1764 levels (a table holds ≤ 1999); 140 ms per level
COLS = ("leaf", "s_dark", "s_lit", "r_dark", "r_lit", "sun")

ma = np.r_[0, np.arange(4, 255, 2)]
steps = np.r_[ma, ma[-2:0:-1]]                       # up, then down to 4 (0 starts the next repetition)
levels = np.repeat(steps, HOLD)

amb = h.connect(PORT)
try:
    rep = amb.repeat("ledcurve", levels, PERIOD_US, REPEAT)
finally:
    amb.lights_off()
    amb.close()

rows = []
for r in range(rep.count):
    st = {c: rep.stack(c)[r].reshape(len(steps), HOLD)[:, HOLD - 3:] for c in COLS}
    for i, m in enumerate(steps):
        rows.append([r, i, int(m), int(i >= len(ma))] + [float(np.median(st[c][i])) for c in COLS])
rows = np.array(rows)
hdr = "rep,step,mA,down," + ",".join(COLS)
np.savetxt(OUT, rows, delimiter=",", header=hdr, comments="", fmt="%.6g")
print(f"{rep.count} repetitions x {len(steps)} steps -> {OUT}")

# ── the curve: leaf minus its 0 mA level, against the current ─────────────────────────────────
leaf = {}
for m in ma:
    sel = rows[:, 2] == m
    leaf[m] = rows[sel, 4].mean()
L0 = leaf[0]
I = ma[1:].astype(float)
L = np.array([leaf[m] - L0 for m in ma[1:]])
up = np.array([rows[(rows[:, 2] == m) & (rows[:, 3] == 0), 4].mean() for m in ma[1:]]) - L0
dn = np.array([rows[(rows[:, 2] == m) & (rows[:, 3] == 1), 4].mean() for m in ma[1:-1]] + [np.nan]) - L0  # 254: up only
chord = L[-1] / I[-1]
print(f"leaf at 0 mA {L0:.1f} counts; at 254 mA +{L[-1]:.1f}; chord {chord:.3f} counts/mA")
for m in (4, 10, 20, 50, 100, 150, 200):
    i = int(np.argmin(abs(I - m)))
    print(f"  {I[i]:5.0f} mA: light / chord-line {L[i] / (chord * I[i]):.4f}   up-down {(up[i] - dn[i]) / L[-1] * 100:+.2f} % of full")
q = np.polyfit(I, L, 2)
print(f"quadratic fit: L = {q[2]:.2f} + {q[1]:.4f}·I {q[0]:+.3e}·I²  (curvature over 0–254 mA: {q[0] * 254 ** 2 / L[-1] * 100:+.1f} % of full)")


def light_of(lv):
    lv = h.actual_ma(lv)
    return np.where(lv == 0, 0.0, np.interp(lv, I, L))


def pred_gain(levels, period_us, freqs):
    """Relative modulation of the light / of the current at freqs, the light through the curve."""
    t = np.arange(len(levels)) * period_us / 1e6
    a = h.actual_ma(levels).astype(float)
    lt = light_of(levels)
    A, a0 = h.ls_phasors(t, a, freqs, trend=False)
    Y, y0 = h.ls_phasors(t, lt, freqs, trend=False)
    return np.abs((Y / y0) / (A / a0))


sp = h.plan_sine(10, 0, 254, 0, amb=None)
print(f"predicted leaf gain, sine 10 Hz: {pred_gain(sp.levels, sp.period_us, [sp.f])[0]:.4f}   (2026-12-11: 0.980)")
sp = h.plan_sine(82.5, 0, 254, 0, amb=None)
print(f"predicted leaf gain, sine 82.5 Hz (8 samples): {pred_gain(sp.levels, sp.period_us, [sp.f])[0]:.4f}   (0.953)")
ms = h.plan_multisine(0.5, 50, 0, 254, 0, amb=None)
g = pred_gain(ms.levels, ms.period_us, ms.tones)
print(f"predicted leaf gain, multisine tones: {g.min():.4f}–{g.max():.4f}   (0.945–0.960)")
sq = h.plan_square(2, 0, 254, 0, amb=None)
print(f"predicted leaf gain, square 2 Hz: {pred_gain(sq.levels, sq.period_us, [sq.f])[0]:.4f}   (1.0015)")
