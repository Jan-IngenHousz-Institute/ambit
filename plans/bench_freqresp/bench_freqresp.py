#!/usr/bin/env python3
"""Bench runner for plans/FREQ_RESPONSE_BENCH.md (ambit branch feat/fluo-freq-response).

Drives the AMBIT_DIAG_TRIGGER console verbs of the diag image (tastep / tamod / tasq),
stores every reply verbatim plus one CSV per run, and draws the plots each check needs.

    python bench_freqresp.py --port COM14 check
    python bench_freqresp.py --port COM14 step    --target fluo_paper
    python bench_freqresp.py --port COM14 levels  --target fluo_paper
    python bench_freqresp.py --port COM14 square  --target fluo_paper
    python bench_freqresp.py --port COM14 thermal --target fluo_paper
    python bench_freqresp.py replot runs/<run-dir>
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import serial  # noqa: E402
import serial.tools.list_ports  # noqa: E402

BAUD = 115200
KIT_DIR = Path(__file__).resolve().parent
HELLO_RE = re.compile(r"NEW\s+(?P<name>.*?)\s+Ready(?:\s+FW:(?P<fw>\S+))?")
ROW_RE = re.compile(r"-?\d+(?:,-?\d+)+")
RAW_COLS = ["sun", "leaf", "s_dark", "s_lit", "r_dark", "r_lit", "s730", "r730"]
UART_BYTES_PER_S = BAUD / 10


class DeviceError(RuntimeError):
    pass


def open_port(device: str, timeout: float = 0.5) -> serial.Serial:
    ser = serial.Serial()
    ser.port = device
    ser.baudrate = BAUD
    ser.timeout = timeout
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def say_hello(ser: serial.Serial, wait: float = 1.5):
    for _ in range(3):                     # the first byte after idle can be eaten by a sleep wake
        ser.reset_input_buffer()
        ser.write(b"hello\n")
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            line = ser.readline().decode("ascii", errors="replace").strip()
            m = HELLO_RE.search(line)
            if m:
                return m
    return None


def find_ambit(port: str | None):
    candidates = [port] if port else [p.device for p in serial.tools.list_ports.comports()]
    for dev in candidates:
        try:
            ser = open_port(dev)
        except (serial.SerialException, OSError):
            continue
        m = say_hello(ser)
        if m:
            return ser, m
        ser.close()
    raise SystemExit(f"no AMBIT answered `hello` on {candidates or 'any port'}")


def command(ser: serial.Serial, cmd: str, verb: str, timeout_s: float) -> list[str]:
    say_hello(ser, wait=0.8)               # wake + latch TEXT host before a long command
    ser.reset_input_buffer()
    ser.write((cmd + "\n").encode("ascii"))
    lines: list[str] = []
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="replace").strip()
        if not line:
            continue
        lines.append(line)
        if line == f"{verb} end" or line.startswith("ERROR") or line == "BAD COMMAND":
            return lines
        if verb == "tasq" and line.startswith("tasq:"):
            return lines
    raise DeviceError(f"timeout after {timeout_s:.0f} s waiting for '{verb}' reply to {cmd!r}; "
                      f"{len(lines)} lines received")


@dataclass
class Run:
    name: str
    cmd: str
    headers: dict = field(default_factory=dict)
    cols: dict = field(default_factory=dict)

    def __len__(self):
        return len(next(iter(self.cols.values()))) if self.cols else 0


def _num(v: str):
    try:
        return int(v)
    except ValueError:
        try:
            return float(v)
        except ValueError:
            return v


def parse_reply(name: str, cmd: str, verb: str, lines: list[str]) -> Run:
    run = Run(name, cmd)
    header = None
    rows = []
    for ln in lines:
        if ln.startswith("ERROR") or ln == "BAD COMMAND":
            raise DeviceError(f"{cmd!r} -> {ln}")
        if ln.startswith(verb + ":") or ln.startswith(verb + "_writes:"):
            for tok in ln.split(":", 1)[1].split():
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    run.headers[k] = _num(v)
        elif ln.startswith("idx,"):
            header = ln.split(",")
        elif header and ln == f"{verb} end":
            break
        elif header and ROW_RE.fullmatch(ln):
            vals = [int(x) for x in ln.split(",")]
            if len(vals) == len(header):
                rows.append(vals)
    if header:
        if not rows:
            raise DeviceError(f"{cmd!r} returned no data rows (rc={run.headers.get('rc')})")
        arr = np.array(rows, dtype=np.int64).reshape(-1, len(header))
        run.cols = {h: arr[:, i] for i, h in enumerate(header)}
    if run.headers.get("rc", 0) != 0:
        print(f"  WARNING {name}: device rc={run.headers['rc']} (got {run.headers.get('got')} rows)")
    return run


def calc_signal(dark, lit, num=1):
    dark = np.asarray(dark, dtype=np.float64)
    lit = np.asarray(lit, dtype=np.float64)
    b = np.trunc((lit - dark + 250.0) + 98.0 - dark * 0.006 / num)
    out = np.where(b > 0, b, 0.0)
    return np.where(lit + 250 < dark, 0.0, out)


def derived(run: Run) -> dict:
    c = run.cols
    s630 = calc_signal(c["s_dark"], c["s_lit"])
    r630 = calc_signal(c["r_dark"], c["r_lit"])
    with np.errstate(divide="ignore", invalid="ignore"):
        fr = np.where(r630 > 0, s630 / r630, np.nan)
    return {"s_sig": (c["s_lit"] - c["s_dark"]).astype(float),
            "r_sig": (c["r_lit"] - c["r_dark"]).astype(float),
            "s630": s630, "r630": r630, "FR": fr}


class Session:
    def __init__(self, check: str, target: str, out: Path | None, ser=None, hello=None, args=None):
        stamp = time.strftime("%y%m%d_%H%M%S")
        self.dir = (out or KIT_DIR / "runs") / f"{stamp}_{check}_{target}"
        self.dir.mkdir(parents=True, exist_ok=False)
        self.ser = ser
        self.runs: dict[str, Run] = {}
        self.meta = {"check": check, "target": target, "started": time.strftime("%Y-%m-%d %H:%M:%S"),
                     "port": getattr(ser, "port", None),
                     "device": hello.group("name") if hello else None,
                     "fw": hello.group("fw") if hello else None,
                     "args": {k: v for k, v in vars(args).items() if k != "func"} if args else {},
                     "runs": {}}
        self._save_meta()
        print(f"run dir: {self.dir}")

    def _save_meta(self):
        (self.dir / "meta.json").write_text(json.dumps(self.meta, indent=2, default=str))

    def device_run(self, name: str, cmd: str, verb: str, timeout_s: float) -> Run:
        print(f"  {name}: {cmd}  (timeout {timeout_s:.0f} s)", flush=True)
        lines = command(self.ser, cmd, verb, timeout_s)
        (self.dir / f"{name}.log").write_text("\n".join(lines) + "\n")
        run = parse_reply(name, cmd, verb, lines)
        if run.cols:
            hdr = list(run.cols)
            arr = np.column_stack([run.cols[h] for h in hdr])
            np.savetxt(self.dir / f"{name}.csv", arr, fmt="%d", delimiter=",", header=",".join(hdr), comments="")
        self.runs[name] = run
        self.meta["runs"][name] = {"cmd": cmd, "verb": verb, "headers": run.headers}
        self._save_meta()
        return run

    def write_summary(self, summary: dict, text: str):
        (self.dir / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
        (self.dir / "summary.txt").write_text(text, encoding="utf-8")
        print(text)


def load_session(run_dir: Path):
    meta = json.loads((run_dir / "meta.json").read_text())
    runs = {}
    for name, info in meta["runs"].items():
        run = Run(name, info["cmd"], info.get("headers", {}))
        csv = run_dir / f"{name}.csv"
        if csv.exists():
            arr = np.loadtxt(csv, delimiter=",", skiprows=1, dtype=np.int64, ndmin=2)
            hdr = csv.read_text().splitlines()[0].split(",")
            run.cols = {h: arr[:, i] for i, h in enumerate(hdr)}
        runs[name] = run
    return meta, runs


def _finish(run_dir, session, summary, text):
    if session:
        session.write_summary(summary, text)
    else:
        (run_dir / "summary.json").write_text(json.dumps(summary, indent=2, default=float))
        (run_dir / "summary.txt").write_text(text, encoding="utf-8")
        print(text)


def tamod_timeout(n, period_us):
    return n * period_us / 1e6 + n * 90 / UART_BYTES_PER_S + 15


def tastep_timeout(rows, rest_ms, d_max_us):
    return rows * (rest_ms / 1e3 + max(d_max_us, 0) / 1e6 + 0.003) + rows * 80 / UART_BYTES_PER_S + 15


def robust_sd(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if len(x) < 2:
        return float("nan")
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def group_median(key, values):
    keys = np.unique(key)
    return keys, np.array([np.nanmedian(values[key == k]) for k in keys])


def intervals(x, mask):
    out, start, prev = [], None, None
    for xi, m in zip(x, mask):
        if m and start is None:
            start = xi
        if not m and start is not None:
            out.append([float(start), float(prev)])
            start = None
        prev = xi
    if start is not None:
        out.append([float(start), float(prev)])
    return out


def first_crossing(x, y, level):
    idx = np.where(y >= level)[0]
    if len(idx) == 0:
        return float("nan")
    i = idx[0]
    if i == 0:
        return float(x[0])
    x0, x1, y0, y1 = x[i - 1], x[i], y[i - 1], y[i]
    return float(x0 + (level - y0) * (x1 - x0) / (y1 - y0)) if y1 != y0 else float(x1)


# ── B1 ───────────────────────────────────────────────────────────────────────────────

def run_step(args, ser, hello):
    s = Session("step", args.target, args.out, ser, hello, args)
    n_steps = (args.d_end - args.d_start) // args.d_step + 1
    rows = n_steps * args.reps
    for direction in (["rise", "fall"] if args.only is None else [args.only]):
        lo, hi = (args.lo, args.hi) if direction == "rise" else (args.hi, args.lo)
        cmd = f"tastep,{lo},{hi},{args.d_start},{args.d_step},{n_steps},{args.reps},{args.rest_ms}"
        s.device_run(direction, cmd, "tastep", tastep_timeout(rows, args.rest_ms, args.d_end))
    analyse_step(s.dir, s.runs, s)


def analyse_step(run_dir, runs, session=None):
    summary, lines = {}, []
    fig, ax = plt.subplots(2, 2, figsize=(13, 8.5))
    for direction, run in runs.items():
        if not run.cols:
            continue
        c = run.cols
        d_set = c["d_set_us"]
        _, xd = group_median(d_set, c["d_us"].astype(float))
        dv = derived(run)
        keys = np.unique(d_set)
        neg_plateau = d_set <= keys[min(4, len(keys) - 1)]
        pos_plateau = d_set >= keys[max(len(keys) - 5, 0)]
        res = {"rows": len(run), "write_max_us": run.headers.get("write_max_us"),
               "write_min_us": run.headers.get("write_min_us"), "errors": run.headers.get("errors")}
        for name in ("s_dark", "r_dark", "sun", "leaf"):
            y = c[name].astype(float)
            _, med = group_median(d_set, y)
            k = xd
            y0, y1 = np.median(y[neg_plateau]), np.median(y[pos_plateau])
            span = y1 - y0
            noise = robust_sd(y[pos_plateau])
            if abs(span) < 5 * max(noise, 1.0):
                res[name] = {"span": float(span), "note": "no visible step (span < 5 sd)"}
                continue
            norm = (med - y0) / span
            ax[0, 0].plot(k, norm, marker=".", lw=0.8, label=f"{direction} {name}")
            pos = k >= 0
            res[name] = {"span": float(span), "noise_sd": noise,
                         "t10_us": first_crossing(k[pos], norm[pos], 0.1),
                         "t90_us": first_crossing(k[pos], norm[pos], 0.9),
                         "t99_us": first_crossing(k[pos], norm[pos], 0.99),
                         "at_d0": float(norm[np.argmin(np.abs(k))])}
        for name in ("s630", "r630", "FR"):
            y = dv[name]
            _, med = group_median(d_set, y)
            k = xd
            p_old, p_new = np.nanmedian(y[neg_plateau]), np.nanmedian(y[pos_plateau])
            sd = np.nanmax([robust_sd(y[neg_plateau]), robust_sd(y[pos_plateau])])
            tol = max(3.0 * sd / np.sqrt(max(run.headers.get("reps", 1), 1)),
                      0.005 * abs(np.nanmean([p_old, p_new])))
            bad = (np.abs(med - p_old) > tol) & (np.abs(med - p_new) > tol)
            res[name] = {"old": float(p_old), "new": float(p_new),
                         "step_pct": float(100 * (p_new - p_old) / p_old) if p_old else float("nan"),
                         "tol": float(tol), "corrupt_d_us": intervals(k, bad)}
            axi = ax[0, 1] if name != "FR" else ax[1, 0]
            axi.plot(k, med / p_old if p_old else med, marker=".", lw=0.8, label=f"{direction} {name}")
        ax[1, 1].plot(d_set, c["d_us"] - d_set, ".", ms=2, label=direction)
        summary[direction] = res
    ax[0, 0].set(title="darks, normalised step (0 = old level, 1 = new level)",
                 xlabel="d = edge - write done [us]", ylabel="normalised")
    ax[0, 1].set(title="PAM (firmware calc_signal) / old-level value", xlabel="d [us]", ylabel="relative")
    ax[1, 0].set(title="F/R / old-level value", xlabel="d [us]", ylabel="relative")
    ax[1, 1].set(title="timing: measured d - requested d", xlabel="d set [us]", ylabel="us")
    for a in ax.flat:
        a.grid(alpha=0.3)
        a.axvline(0, color="k", lw=0.6)
        a.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(run_dir / "step.png", dpi=130)
    plt.close(fig)
    lines.append("B1 step response / keep-out window  (d = edge - write completion, us)")
    for direction, res in summary.items():
        lines.append(f"\n[{direction}] rows={res['rows']} write {res['write_min_us']}..{res['write_max_us']} us "
                     f"errors={res['errors']}")
        for name in ("s_dark", "r_dark", "sun", "leaf"):
            r = res.get(name, {})
            if "t90_us" in r:
                lines.append(f"  {name:6s} span={r['span']:9.1f}  t10={r['t10_us']:7.1f}  t90={r['t90_us']:7.1f}  "
                             f"t99={r['t99_us']:7.1f}  level@d=0: {r['at_d0']:.3f}")
            elif r:
                lines.append(f"  {name:6s} {r.get('note')} (span {r.get('span'):.1f})")
        for name in ("s630", "r630", "FR"):
            r = res[name]
            win = (", ".join(f"{a:.0f}..{b:.0f}" for a, b in r["corrupt_d_us"]) + " us"
                   if r["corrupt_d_us"] else "none")
            lines.append(f"  {name:6s} old={r['old']:.4g} new={r['new']:.4g} step={r['step_pct']:+.2f}%  "
                         f"corrupted d: {win}")
    _finish(run_dir, session, summary, "\n".join(lines) + "\n")


# ── B2 ───────────────────────────────────────────────────────────────────────────────

DEFAULT_LEVELS = [0, 4, 8, 16, 32, 48, 64, 96, 128, 160, 192, 224, 255]


def run_levels(args, ser, hello):
    s = Session("levels", args.target, args.out, ser, hello, args)
    levels = [int(x) for x in args.levels.split(",")] if args.levels else DEFAULT_LEVELS
    order = [(lv, "up") for lv in levels]
    if not args.no_down:
        order += [(lv, "down") for lv in reversed(levels[:-1])]
    for lv, direction in order:
        cmd = f"tamod,{lv},{lv},0,{args.n},{args.period_us},0"
        s.device_run(f"L{lv:03d}_{direction}", cmd, "tamod", tamod_timeout(args.n, args.period_us))
        time.sleep(args.dark_s)
    analyse_levels(s.dir, s.runs, s)


def analyse_levels(run_dir, runs, session=None):
    chans = ["sun", "leaf", "s_dark", "s_lit", "r_dark", "r_lit"]
    pam = ["s630", "r630", "FR"]
    table = []
    for name, run in runs.items():
        if not run.cols:
            continue
        dv = derived(run)
        row = {"name": name, "mA": int(run.cols["act_mA"][0]), "dir": name.split("_")[-1], "n": len(run)}
        for ch in chans:
            x = run.cols[ch].astype(float)
            row[ch] = (float(x.mean()), float(x.std(ddof=1)), int(x.min()), int(x.max()))
        for ch in pam:
            x = dv[ch][np.isfinite(dv[ch])]
            row[ch] = (float(x.mean()), float(x.std(ddof=1)), float(x.min()), float(x.max()))
        table.append(row)
    up = sorted([r for r in table if r["dir"] == "up"], key=lambda r: r["mA"])
    down = {r["mA"]: r for r in table if r["dir"] == "down"}
    ma = np.array([r["mA"] for r in up], dtype=float)
    base = up[0]
    summary = {"levels": table, "flags": []}
    lines = [f"B2 static levels  (n={base['n']} samples per level, base level {base['mA']} mA)", ""]
    fig, ax = plt.subplots(2, 2, figsize=(13, 8.5))
    low = ma <= ma.max() / 2
    lines.append("raw means per level (counts):")
    lines.append("  mA  " + "".join(f"{ch:>10s}" for ch in chans))
    for r in up:
        lines.append(f"  {r['mA']:3d} " + "".join(f"{r[ch][0]:10.1f}" for ch in chans))
    lines.append("")
    lines.append("darks: low-half linear fit, residual (% of span), local slope ratio")
    for ch in ["s_dark", "r_dark", "sun", "leaf", "s_lit", "r_lit"]:
        m = np.array([r[ch][0] for r in up])
        sd = np.array([r[ch][1] for r in up])
        span = m.max() - m.min()
        if ch in ("s_dark", "r_dark", "sun", "leaf"):
            ax[0, 0].plot(ma, m - m[0], marker="o", label=ch)
            ax[1, 1].plot(ma, sd, marker=".", label=ch)
        if span < 10 * max(np.median(sd), 1.0) or low.sum() < 3:
            lines.append(f"  {ch:6s} no significant response (span {span:.1f} counts)")
            continue
        p = np.polyfit(ma[low], m[low], 1)
        resid = 100 * (m - np.polyval(p, ma)) / span
        if ch in ("s_dark", "r_dark", "sun", "leaf"):
            ax[0, 1].plot(ma, resid, marker="o", label=ch)
        slopes = np.diff(m) / np.diff(ma)
        ratio = slopes / p[0] if p[0] else slopes * np.nan
        n = np.array([r["n"] for r in up], dtype=float)
        sem_seg = np.sqrt(sd[:-1] ** 2 / n[:-1] + sd[1:] ** 2 / n[1:])
        resolved = np.abs(p[0] * np.diff(ma)) > 5 * sem_seg
        ratio = np.where(resolved, ratio, np.nan)
        if not np.isfinite(ratio).any():
            lines.append(f"  {ch:6s} slope {p[0]:+.2f} counts/mA: steps not resolved above noise")
            continue
        worst = int(np.nanargmin(ratio))
        lines.append(f"  {ch:6s} slope {p[0]:+.2f} counts/mA, max |resid| {np.nanmax(np.abs(resid)):.1f}%, "
                     f"min local slope {ratio[worst]:.2f}x of fit between {ma[worst]:.0f}-{ma[worst + 1]:.0f} mA, "
                     f"raw min/max {min(r[ch][2] for r in up)}/{max(r[ch][3] for r in up)}")
        if ratio[worst] < 0.5:
            summary["flags"].append(f"{ch}: slope collapses above {ma[worst]:.0f} mA -> clipping / compression")
    lines.append("")
    lines.append("PAM vs level (firmware calc_signal, uncalibrated): change vs base level, +-2 SEM")
    lines.append("  mA  " + "".join(f"{ch:>22s}" for ch in pam) + "   up-down(FR)")
    for r in up:
        cells = []
        for ch in pam:
            m0, s0 = base[ch][0], base[ch][1]
            m, s = r[ch][0], r[ch][1]
            pct = 100 * (m - m0) / m0 if m0 else float("nan")
            err = 200 * np.sqrt((s / np.sqrt(r["n"])) ** 2 + (s0 / np.sqrt(base["n"])) ** 2) / abs(m0) if m0 else float("nan")
            cells.append(f"{pct:+9.2f}% +-{err:5.2f}%   ")
        hyst = ""
        if r["mA"] in down and r["FR"][0]:
            hyst = f"{100 * (down[r['mA']]['FR'][0] - r['FR'][0]) / r['FR'][0]:+.2f}%"
        lines.append(f"  {r['mA']:3d} " + "".join(cells) + "  " + hyst)
    for ch in pam:
        rel = np.array([100 * (r[ch][0] - base[ch][0]) / base[ch][0] if base[ch][0] else np.nan for r in up])
        ax[1, 0].plot(ma, rel, marker="o", label=ch)
    ax[0, 0].set(title="dark means minus base level", xlabel="actinic [mA]", ylabel="counts")
    ax[0, 1].set(title="dark residual vs low-half linear fit", xlabel="actinic [mA]", ylabel="% of span")
    ax[1, 0].set(title="PAM change vs base level", xlabel="actinic [mA]", ylabel="%")
    ax[1, 1].set(title="sample sd per level", xlabel="actinic [mA]", ylabel="counts")
    for a in ax.flat:
        a.grid(alpha=0.3)
        a.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(run_dir / "levels.png", dpi=130)
    plt.close(fig)
    lines.append("")
    lines += [f"FLAG: {f}" for f in summary["flags"]] or ["no clipping flags"]
    _finish(run_dir, session, summary, "\n".join(lines) + "\n")


# ── B3 ───────────────────────────────────────────────────────────────────────────────

def square_presets(lo, hi):
    return [("sq_1hz", lo, hi, 100, 1000, 5000),
            ("sq_10hz", lo, hi, 25, 1000, 2000),
            ("sq_100hz", lo, hi, 5, 1000, 1000),
            ("ctrl_static", 128, 128, 0, 1000, 2000),
            ("ctrl_writes", 128, 128, 1, 1000, 2000)]


def run_square(args, ser, hello):
    s = Session("square", args.target, args.out, ser, hello, args)
    for name, lo, hi, half, n, period in square_presets(args.lo, args.hi):
        s.device_run(name, f"tamod,{lo},{hi},{half},{n},{period},{args.wdelay_us}", "tamod",
                     tamod_timeout(n, period))
        time.sleep(args.dark_s)
    analyse_square(s.dir, s.runs, s)


def analyse_square(run_dir, runs, session=None):
    summary, lines = {}, ["B3 square wave: fold-averaged response per square period", ""]
    sq = {k: v for k, v in runs.items() if k.startswith("sq_") and v.cols}
    fig, ax = plt.subplots(max(len(sq), 1), 3, figsize=(15, 3.6 * max(len(sq), 1)), squeeze=False)
    for row, (name, run) in enumerate(sq.items()):
        c, dv, h = run.cols, derived(run), run.headers
        half = int(h["half"])
        per = 2 * half
        ncyc = len(run) // per
        sl = slice(per, ncyc * per)
        phase = np.arange(per)
        res = {"cycles_used": ncyc - 1, "write_max_us": h.get("write_max_us"), "guard_late": h.get("guard_late"),
               "max_late_us": h.get("max_late_us"), "errors": h.get("errors"), "quiet": h.get("quiet")}
        expected = np.where((np.arange(len(run)) // half) % 2 == 1, h["hi_mA"], h["lo_mA"])
        res["table_ok"] = bool(np.all(c["act_mA"] == expected))
        w = c["w_us"][c["w_us"] >= 0]
        res["w_us_range"] = [int(w.min()), int(w.max())] if len(w) else None
        for name_y, y, axi in (("s_dark", c["s_dark"], 0), ("r_dark", c["r_dark"], 0),
                               ("s630", dv["s630"], 1), ("r630", dv["r630"], 1), ("FR", dv["FR"], 2)):
            y = np.asarray(y, dtype=float)[sl].reshape(-1, per)
            fold = np.nanmean(y, axis=0)
            m_lo, m_hi = np.nanmean(fold[1:half]), np.nanmean(fold[half + 1:])
            sd = robust_sd(y[:, 1:half].ravel())
            sem = sd / np.sqrt(y.shape[0]) if sd else float("nan")
            res[name_y] = {"lo": float(m_lo), "hi": float(m_hi),
                           "hi_vs_lo_pct": float(100 * (m_hi - m_lo) / m_lo) if m_lo else float("nan"),
                           "first_after_down_sigma": float((fold[0] - m_lo) / sem),
                           "first_after_up_sigma": float((fold[half] - m_hi) / sem)}
            if axi:
                ax[row, axi].plot(phase, (fold - m_lo) / m_lo, marker=".", lw=0.8, label=name_y)
            else:
                rng = (fold.max() - fold.min()) or 1.0
                ax[row, axi].plot(phase, (fold - fold.min()) / rng, marker=".", lw=0.8, label=name_y)
        for j, title in enumerate(["darks (normalised)", "PAM relative to low half", "F/R relative to low half"]):
            a = ax[row, j]
            a.axvline(half - 0.5, color="k", lw=0.6)
            a.set(title=f"{name}: {title}", xlabel="sample in square period")
            a.grid(alpha=0.3)
            a.legend(fontsize=7)
        summary[name] = res
        lines.append(f"[{name}] cycles={res['cycles_used']} table_ok={res['table_ok']} "
                     f"write_max={res['write_max_us']} us w_us={res['w_us_range']} guard_late={res['guard_late']} "
                     f"max_late={res['max_late_us']} us quiet={res['quiet']}")
        for k in ("s630", "r630", "FR"):
            r = res[k]
            lines.append(f"  {k:5s} hi vs lo {r['hi_vs_lo_pct']:+.2f}%   first sample after up "
                         f"{r['first_after_up_sigma']:+.1f} SEM, after down {r['first_after_down_sigma']:+.1f} SEM")
    fig.tight_layout()
    fig.savefig(run_dir / "square.png", dpi=120)
    plt.close(fig)
    cs, cw = runs.get("ctrl_static"), runs.get("ctrl_writes")
    if cs and cw and cs.cols and cw.cols:
        ds, dw = derived(cs), derived(cw)
        lines.append("")
        lines.append("write control (128 mA both, writes vs none): sd ratio and mean shift")
        ctrl = {}
        for k in ("s630", "r630", "FR"):
            ratio = np.nanstd(dw[k]) / np.nanstd(ds[k])
            shift = 100 * (np.nanmean(dw[k]) - np.nanmean(ds[k])) / np.nanmean(ds[k])
            ctrl[k] = {"sd_ratio": float(ratio), "mean_shift_pct": float(shift)}
            lines.append(f"  {k:5s} sd(writes)/sd(none) = {ratio:.3f}   mean shift {shift:+.2f}%")
        ctrl["writes"] = cw.headers.get("n")
        ctrl["write_max_us"] = cw.headers.get("write_max_us")
        summary["control"] = ctrl
    _finish(run_dir, session, summary, "\n".join(lines) + "\n")


# ── B4 ───────────────────────────────────────────────────────────────────────────────

def run_thermal(args, ser, hello):
    s = Session("thermal", args.target, args.out, ser, hello, args)
    cmd = f"tamod,0,{args.hi},{args.half},{3 * args.half},{args.period_us},0"
    s.device_run("thermal", cmd, "tamod", tamod_timeout(3 * args.half, args.period_us))
    analyse_thermal(s.dir, s.runs, s)


def fit_exp(t, y):
    best = (np.inf, np.nan, np.nan, np.nan)
    for tau in np.logspace(-1, 3, 400):
        X = np.column_stack([np.ones_like(t), np.exp(-t / tau)])
        coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        err = float(np.sum((X @ coef - y) ** 2))
        if err < best[0]:
            best = (err, tau, coef[0], coef[1])
    return best[1], best[2], best[3]


def analyse_thermal(run_dir, runs, session=None):
    run = runs["thermal"]
    c, dv, h = run.cols, derived(run), run.headers
    t = c["t_us"] / 1e6
    on = c["act_mA"] > 0
    off_before = (~on) & (np.arange(len(run)) < np.argmax(on))
    summary, lines = {}, [f"B4 thermal droop at {h['hi_mA']} mA ({on.sum()} samples on, "
                          f"{h['period_us'] / 1e3:.0f} ms period)", ""]
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.5))
    t_on = t[on] - t[on][0]
    for ch in ("r_dark", "s_dark", "sun", "leaf"):
        y = c[ch].astype(float)
        y_off = np.median(y[off_before]) if off_before.any() else 0.0
        y_on = y[on] - y_off
        if abs(y_on[1:6].mean()) < 10 * max(robust_sd(y[off_before]), 1.0):
            lines.append(f"  {ch:6s} no significant actinic signal")
            continue
        rel = y_on / y_on[1:6].mean()
        tau, A, B = fit_exp(t_on[1:], rel[1:])
        droop = 100 * (rel[-20:].mean() - 1)
        summary[ch] = {"droop_end_pct": float(droop), "tau_s": float(tau), "asymptote": float(A)}
        lines.append(f"  {ch:6s} droop over {t_on[-1]:.0f} s: {droop:+.2f}%   fit tau={tau:.1f} s "
                     f"asymptote {100 * (A - 1):+.2f}%")
        ax[0].plot(t_on, rel, lw=0.8, label=ch)
    for k in ("s630", "r630", "FR"):
        y = dv[k]
        on_m, off_m = np.nanmean(y[on]), np.nanmean(y[~on])
        first, last = np.nanmean(y[on][1:51]), np.nanmean(y[on][-50:])
        summary[k] = {"on_vs_off_pct": float(100 * (on_m - off_m) / off_m),
                      "drift_on_pct": float(100 * (last - first) / first)}
        lines.append(f"  {k:5s} on vs off {summary[k]['on_vs_off_pct']:+.2f}%   drift while on "
                     f"{summary[k]['drift_on_pct']:+.2f}%")
        ax[1].plot(t, y / off_m, lw=0.6, label=k)
    ax[0].set(title="actinic seen by the photodiodes, relative to first on-samples",
              xlabel="time since on [s]", ylabel="relative")
    ax[1].set(title="PAM over the whole run, relative to off", xlabel="time [s]", ylabel="relative")
    for a in ax:
        a.grid(alpha=0.3)
        a.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(run_dir / "thermal.png", dpi=130)
    plt.close(fig)
    _finish(run_dir, session, summary, "\n".join(lines) + "\n")


def run_check(args, ser, hello):
    print(f"device '{hello.group('name')}' firmware {hello.group('fw') or '(unreported)'} on {ser.port}")
    for verb, probe in (("tamod", "tamod,999,0,0,0,0,0"), ("tastep", "tastep,999,0,0,0,0,0,0"),
                        ("tasq", "tasq,999,0,0,0")):
        try:
            lines = command(ser, probe, verb, 3)
        except DeviceError:
            lines = []
        reply = lines[-1] if lines else "(no reply)"
        print(f"  {verb:6s} {'present' if reply.startswith(f'ERROR {verb}') else 'MISSING'}   ({reply})")


ANALYSES = {"step": analyse_step, "levels": analyse_levels, "square": analyse_square, "thermal": analyse_thermal}


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--port")
    p.add_argument("--out", type=Path)
    sub = p.add_subparsers(dest="check", required=True)
    sp = sub.add_parser("check"); sp.set_defaults(func=run_check)
    sp = sub.add_parser("step")
    sp.add_argument("--target", default="fluo_paper")
    sp.add_argument("--lo", type=int, default=0); sp.add_argument("--hi", type=int, default=255)
    sp.add_argument("--d-start", type=int, default=-700); sp.add_argument("--d-end", type=int, default=2000)
    sp.add_argument("--d-step", type=int, default=20); sp.add_argument("--reps", type=int, default=5)
    sp.add_argument("--rest-ms", type=int, default=5); sp.add_argument("--only", choices=["rise", "fall"])
    sp.set_defaults(func=run_step)
    sp = sub.add_parser("levels")
    sp.add_argument("--target", default="fluo_paper"); sp.add_argument("--levels")
    sp.add_argument("--n", type=int, default=200); sp.add_argument("--period-us", type=int, default=5000)
    sp.add_argument("--dark-s", type=float, default=2.0); sp.add_argument("--no-down", action="store_true")
    sp.set_defaults(func=run_levels)
    sp = sub.add_parser("square")
    sp.add_argument("--target", default="fluo_paper")
    sp.add_argument("--lo", type=int, default=0); sp.add_argument("--hi", type=int, default=255)
    sp.add_argument("--wdelay-us", type=int, default=0); sp.add_argument("--dark-s", type=float, default=2.0)
    sp.set_defaults(func=run_square)
    sp = sub.add_parser("thermal")
    sp.add_argument("--target", default="fluo_paper"); sp.add_argument("--hi", type=int, default=255)
    sp.add_argument("--half", type=int, default=500); sp.add_argument("--period-us", type=int, default=50000)
    sp.set_defaults(func=run_thermal)
    sp = sub.add_parser("replot"); sp.add_argument("run_dir", type=Path); sp.set_defaults(func=None)
    args = p.parse_args(argv)
    if args.check == "replot":
        meta, runs = load_session(args.run_dir)
        ANALYSES[meta["check"]](args.run_dir, runs)
        return
    ser, hello = find_ambit(args.port)
    try:
        args.func(args, ser, hello)
    except DeviceError as e:
        sys.exit(f"device error: {e}")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
