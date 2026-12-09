"""Host helpers for the AMBIT fluorescence frequency-response firmware (fwav / frun / fdump).

Firmware: branch feat/fluo-freq-response; design and bench results in
plans/FREQ_RESPONSE_BENCH.md. Used by fluo_freq_response.ipynb (same folder).

The host builds a table of actinic levels (mA, one per sample) and uploads it with `fwav`.
`frun` then plays it on a fixed EXT_SYNC grid while the AMBIT measures. THE TABLE IS THE
CARRIER: sample k is acquired with the actinic held at table[k]. The level only changes
between ADPD sequences: one AS7341 register write after the read-out, finished ≥ 100 µs
before the next edge.

A run can also play the table R times (repeats; 0 = until stopped), print each sample as it is
acquired (OUT_STREAM: no 1999-sample limit), keep one sum per table position over all repeats
(OUT_AVERAGE), and switch on the far-red treatment slots between samples (farred, slots 3).
Streams and far-red have a longer shortest period: floor() / query_floor() ask the firmware.

Sections
- firmware limits   MIN_PERIOD_US, MAX_PERIOD_US, MAX_SAMPLES, OUT_*, actual_ma(), snap_ma()
- serial link       open_port, wake, find_ambit, upload_table, run_table, query_floor, fdump, abort
- session           connect() -> Ambit: measure(), stream(), floor(), stream_floor(), lights_off(),
                    runs, fdump(), abort()
- run container     Run: time axis, carrier, s630 / r630 / F, raw columns (or per-position means)
- sampling plans    sine_plan(), sweep_period(), stream_plan()
- waveforms         square, sine, multisine (+ odd_log_bins), chirp
- analysis          ls_phasors, lockin, dark, tf_multisine, tf_chirp, plot_run, print_lockin
- live view         LiveModulationPlot (on_update of Ambit.stream: last periods + running lock-in)
"""
import json
import math
import re
import threading
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial
import serial.tools.list_ports

# ── firmware limits ────────────────────────────────────────────────────────────────────────
BAUD = 115200
CHUNK = 96                   # levels per fwav line (do_command.h FMOD_CHUNK_MAX)
MAX_SAMPLES = 1999           # table length, and samples per stored run (PAM.h FMOD_MAX_SAMPLES)
MIN_PERIOD_US = 750          # PAM.cpp kFmodMinPeriodUs: sequence + read-out + one write + guard (1333 Hz)
OUT_STORE, OUT_STREAM, OUT_AVERAGE = 0, 1, 2   # frun's output mode (PAM.h FmodOut)
# Far-red (PAM.cpp kFmodFr*): 6 slots (ts3..ts8) x reps pulses of 200 µs at the far-red current of
# set_currents; reps (≤ 255) is the most whose train fits the period. Reported: fr_reps,
# fr_train_us, fr_on (lit fraction of the period).
FR_SLOTS, FR_PULSE_US, FR_MAX_REPS = 6, 200, 255
MAX_PERIOD_US = 60_000_000   # PAM.cpp kFmodMaxPeriodUs: 60 s per sample
MAX_MA = 254                 # highest LED current: level 255 drives 254 mA (act_led_byte)
MIN_SPP_SINE = 8             # sine_plan(): fewer samples per period make the light a coarse staircase
KNOWN_VIDS = {0x1A86, 0x10C4, 0x0403, 0x303A}   # CH340/CH9102, CP210x, FTDI, Espressif USB

HELLO_RE = re.compile(r"NEW\s+(?P<name>.*?)\s+Ready(?:\s+FW:(?P<fw>\S+))?")
ROW_RE = re.compile(r"-?\d+(?:,-?\d+)+")


class AmbitError(RuntimeError):
    pass


_partial = {}


def _readline(ser):
    """One whole line, or '' if none is complete yet. pyserial's timeout covers the whole
    readline() call, so a host that falls behind can get half a line back; the half is kept until
    its newline arrives, instead of turning one CSV row into two broken (dropped) ones."""
    buf = _partial.pop(id(ser), b"") + ser.readline()
    if buf and not buf.endswith(b"\n"):
        _partial[id(ser)] = buf
        return ""
    return buf.decode("ascii", errors="replace").strip()


def flush_input(ser):
    ser.reset_input_buffer()
    _partial.pop(id(ser), None)


def actual_ma(levels):
    """Table level -> LED current the AS7341 really drives (0..3 off, then 4..254 in 2 mA steps)."""
    lv = np.asarray(levels, dtype=int)
    return np.where(lv <= 3, 0, 4 + 2 * ((np.minimum(lv, 255) - 4) // 2))


def snap_ma(x):
    """Nearest current the LED can drive: 0 (off) or 4, 6 … 254 mA.

    A table of these values is played exactly (act_mA == table). Any other level is rounded
    down by the firmware (5 -> 4, 255 -> 254), and 1–3 switch the LED off.
    """
    x = np.clip(np.asarray(x, dtype=float), 0, MAX_MA)
    on = 4 + 2 * np.rint((np.maximum(x, 4) - 4) / 2)
    return np.where(x < 2, 0, on).astype(int)


def calc_signal(dark, lit, num=1):
    """Firmware calc_signal() (data_utils.cpp): what arrun stores before calibration."""
    dark = np.asarray(dark, dtype=np.float64)
    lit = np.asarray(lit, dtype=np.float64)
    b = np.trunc((lit - dark + 250.0) + 98.0 - dark * 0.006 / num)
    return np.where(lit + 250 < dark, 0.0, np.where(b > 0, b, 0.0))


# ── serial link ────────────────────────────────────────────────────────────────────────────
def open_port(device, timeout=0.2):
    """Open without toggling DTR/RTS, so the ESP32-C3 is not reset into its bootloader."""
    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = device, BAUD, timeout
    ser.dtr = False
    ser.rts = False
    ser.open()
    try:
        # A stream arrives at ~10 kB/s whatever the host does; the Windows default receive buffer
        # (4 kB) would overflow during a slow plot redraw and drop rows.
        ser.set_buffer_size(rx_size=1 << 20)
    except (AttributeError, serial.SerialException):
        pass                    # not Windows, or the driver keeps its own size
    return ser


def wake(ser, tries=4, wait=1.0):
    """Send `hello` until it answers.

    After ~2 min idle the AMBIT light-sleeps, and the first bytes only wake it. A reply also
    latches the text host, so the device does not sleep while we talk.
    """
    for _ in range(tries):
        flush_input(ser)
        ser.write(b"hello\n")
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            m = HELLO_RE.search(_readline(ser))
            if m:
                return m
    raise AmbitError("no reply to hello")


def find_ambit(port=None):
    """(serial, hello match) for `port`, or for the first serial port that answers `hello`."""
    if port:
        candidates = [port]
    else:
        ports = sorted(serial.tools.list_ports.comports(), key=lambda p: p.vid not in KNOWN_VIDS)
        candidates = [p.device for p in ports]
    for dev in candidates:
        try:
            ser = open_port(dev)
        except serial.SerialException:
            continue
        time.sleep(0.3)
        try:
            return ser, wake(ser)
        except AmbitError:
            ser.close()
    raise AmbitError("No AMBIT found. Check the cable, close other programs holding the port, "
                     "or set PORT.")


def _collect(ser, done, timeout):
    lines, deadline = [], time.monotonic() + timeout
    while time.monotonic() < deadline:
        ln = _readline(ser)
        if ln:
            lines.append(ln)
            if done(ln):
                return lines
    raise AmbitError(f"timeout after {timeout:.0f} s; last lines: {lines[-3:]}")


def upload_table(ser, levels):
    """Send the table in acknowledged 96-level chunks and check the device's CRC-32 (zlib)."""
    lv = np.asarray(levels)
    if lv.ndim != 1 or not 1 <= len(lv) <= MAX_SAMPLES:
        raise ValueError(f"table must be 1..{MAX_SAMPLES} levels, got shape {lv.shape}")
    if np.any(lv < 0) or np.any(lv > 255):
        raise ValueError("levels must be 0..255")
    lv = np.rint(lv).astype(np.uint8)
    wake(ser)
    reply = ""
    for off in range(0, len(lv), CHUNK):
        ser.write(f"fwav,{len(lv)},{off},{lv[off:off + CHUNK].tobytes().hex()}\n".encode("ascii"))
        reply = _collect(ser, lambda l: l.startswith(("fwav:", "ERROR")), 3.0)[-1]
        if reply.startswith("ERROR"):
            raise AmbitError(f"upload refused at offset {off}: {reply}")
    m = re.search(r"filled=(\d+) crc=([0-9a-f]+)", reply)
    if int(m[1]) != len(lv) or int(m[2], 16) != zlib.crc32(lv.tobytes()):
        raise AmbitError(f"table mismatch after upload: {reply}")
    return lv


META = ("frun:", "frun_writes:", "frun_ext:", "frun_stream:")


def _parse_kv(ln, head):
    for tok in ln.split(":", 1)[1].split():
        k, v = tok.split("=", 1)
        if k == "crc":
            head[k] = int(v, 16)
        else:
            try:
                head[k] = int(v)
            except ValueError:
                head[k] = float(v)          # fr_on


def parse_block(lines):
    """frun / fdump reply -> (header dict, {column: int array}).

    Every output mode: `frun_stream:` (a stream's first line; head["streamed"] = True), `frun:`,
    `frun_writes:`, `frun_ext:` (any run with a new option) go into the header; the CSV is
    `idx,...` (stored or streamed samples) or `pos,...` (average: count and sums per position).
    head["bad_lines"] counts lines that arrived broken (that row is missing)."""
    head, cols, header, rows, bad = {}, {}, None, [], 0
    for ln in lines:
        if ln.startswith(META):
            if ln.startswith("frun_stream:"):
                head["streamed"] = True
            _parse_kv(ln, head)
        elif ln.startswith(("idx,", "pos,")):
            header = ln.split(",")
        elif header and ln != "frun end":
            vals = ln.split(",")
            if ROW_RE.fullmatch(ln) and len(vals) == len(header):
                rows.append([int(v) for v in vals])
            else:
                bad += 1
    head["bad_lines"] = bad
    if header and rows:
        arr = np.array(rows, dtype=np.int64)
        cols = {h: arr[:, i] for i, h in enumerate(header)}
    return head, cols


def frun_command(period_us, slots=2, wdelay_us=0, persist=False, repeats=None, out=None, farred=None):
    """The frun line. Without repeats/out/farred it is the original call (and gets the original
    reply); an option left at None between given ones is sent empty (= its default)."""
    args = [period_us, slots, wdelay_us, int(bool(persist))]
    opts = [repeats, out, None if farred is None else int(bool(farred))]
    while opts and opts[-1] is None:
        opts.pop()
    return "frun," + ",".join(str(a) for a in args + ["" if o is None else o for o in opts]) + "\n"


def run_table(ser, period_us, n, slots=2, wdelay_us=0, persist=False, repeats=None, out=None,
              farred=None, stop_after_s=None, on_row=None, should_stop=None, keep_rows=True):
    """Play the uploaded table (n levels) and read the result back (≈ 70 bytes per sample at 115200).

    repeats: plays of the table (None/1 = once; 0 = until stopped: give stop_after_s or on_row).
    out: OUT_STORE (rows after the run, ≤ 1999 samples), OUT_STREAM (a row per sample as it is
    acquired), OUT_AVERAGE (count and sums per table position). farred: far-red slots on (slots 3).
    stop_after_s: stop the run after that many seconds (what was acquired is kept).
    on_row(dict): a stream calls it with each sample as it arrives; returning True stops the run.
    should_stop(): checked between lines (≤ 0.2 s apart); True stops the run.
    keep_rows=False: a stream's rows go to on_row only and are not kept as text (long runs); the
    returned cols are then empty.
    A stream has no overall time limit, only an idle one (no line for 5 s + 3 sample periods). An
    interrupted kernel (KeyboardInterrupt) stops the run on the device and returns what came back
    (head["interrupted"]); a second interrupt gives up waiting for the device.
    A stored or averaged reply that lost a row in transfer is re-read with fdump."""
    reps = 1 if repeats is None else repeats
    total = n * reps if reps else int(1e6 * (stop_after_s or 3600) / period_us) + 1
    timeout = total * period_us / 1e6 + total * 70 / (BAUD / 10) + 20
    streaming = out == OUT_STREAM
    idle = 5 + 3 * period_us / 1e6
    wake(ser)
    flush_input(ser)
    ser.write(frun_command(period_us, slots, wdelay_us, persist, repeats, out, farred).encode("ascii"))
    t0 = time.monotonic()
    lines, header, stop, last_stop, summary, interrupted = [], None, False, None, False, False
    deadline = t0 + (idle + 10 if streaming else timeout)
    while time.monotonic() < deadline:
        try:
            now = time.monotonic()
            stop = (stop or (stop_after_s is not None and now - t0 > stop_after_s)
                    or bool(should_stop and should_stop()))
            if stop and not summary and (not streaming and not lines or
                                         streaming and (last_stop is None or now - last_stop > 0.1)):
                ser.write(b"\n")        # the abort byte: until the reply starts (stream: every 0.1 s)
                last_stop = now
            ln = _readline(ser)
            if not ln:
                continue
            if streaming:
                deadline = time.monotonic() + idle
            if ln.startswith("ERROR"):
                raise AmbitError(ln)
            row = header is not None and not summary and ROW_RE.fullmatch(ln)
            if keep_rows or not row:
                lines.append(ln)
            if ln.startswith("frun:"):
                summary = True
            elif ln.startswith("idx,"):
                header = ln.split(",")
            elif row:
                vals = ln.split(",")
                if len(vals) != len(header):
                    if not keep_rows:
                        lines.append(ln)        # counted as a broken line by parse_block
                elif on_row and on_row(dict(zip(header, map(int, vals)))):
                    stop = True
            if ln == "frun end":
                break
        except KeyboardInterrupt:
            if interrupted:
                raise
            stop = interrupted = True
    else:
        raise AmbitError(f"no 'frun end' within {timeout:.0f} s ({len(lines)} lines)" if not streaming
                         else f"stream silent for {idle:.0f} s ({len(lines)} lines kept)")
    head, cols = parse_block(lines)
    head["interrupted"] = interrupted
    head["host_stopped"] = stop
    head["reread"] = 0
    while not streaming and head["reread"] < 2 and not _complete(head, cols):
        head2, cols2 = fdump(ser)
        head2.update(reread=head["reread"] + 1, host_stopped=stop)
        head, cols = head2, cols2
    head["host_s"] = time.monotonic() - t0
    return head, cols


def _complete(head, cols):
    """Every row the summary announces arrived whole (store: got, average: one per position)."""
    if head.get("bad_lines"):
        return False
    first = next(iter(cols.values()), np.empty(0))
    return len(first) == head.get("rows", head.get("got", 0))


FLOOR_RE = re.compile(r"ERROR frun -20 floor_us=(\d+)")


def query_floor(ser, slots=2, wdelay_us=0, repeats=1, out=OUT_STORE, farred=False):
    """Shortest period the firmware accepts for these options with the uploaded table (it asks
    for 750 µs and reads floor_us from the refusal; 750 if accepted, and that run then plays)."""
    wake(ser)
    flush_input(ser)
    ser.write(frun_command(MIN_PERIOD_US, slots, wdelay_us, False, repeats, out, farred).encode("ascii"))
    last = _collect(ser, lambda l: l == "frun end" or l.startswith("ERROR"), 60)[-1]
    m = FLOOR_RE.match(last)
    if m:
        return int(m[1])
    if last == "frun end":
        return MIN_PERIOD_US
    raise AmbitError(last)


def average_means(cols):
    """Average reply (pos, act_mA, count, sum_<col>...) -> per-position columns: pos, act_mA,
    count and the mean of every raw column (float)."""
    cnt = np.maximum(cols["count"], 1).astype(float)
    out = {c: cols[c] for c in ("pos", "act_mA", "count")}
    out.update({c[4:]: cols[c] / cnt for c in cols if c.startswith("sum_")})
    return out


def fdump(ser):
    """Print the last run's block again (if a transfer was lost). A stream's rows are not kept:
    only its summary comes back."""
    wake(ser)
    flush_input(ser)
    ser.write(b"fdump\n")
    return parse_block(_collect(ser, lambda l: l == "frun end", 60))


def abort(ser, wait_s=5.0):
    """Stop a run started elsewhere: send '\\n' (ignored by the console) until the reply begins."""
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        ser.write(b"\n")
        if ser.readline().startswith(b"frun"):
            return True
    return False


# ── run container ──────────────────────────────────────────────────────────────────────────
@dataclass
class Run:
    """One run. Stored or streamed: one row per sample (levels = the table as played, repeats
    unrolled). Averaged: one row per table position, raw columns as means over the repeats, the
    time axis one table long; an average reports no write instants (w_s: meta "w_s", else T/2)."""
    name: str
    levels: np.ndarray          # the levels played, one per row (mA)
    period_us: int
    head: dict
    cols: dict
    meta: dict = field(default_factory=dict)

    @property
    def T(self):                # sample period [s]
        return self.period_us / 1e6

    @property
    def fs(self):
        return 1e6 / self.period_us

    @property
    def t(self):                # edge times [s] on the fixed grid
        return (np.arange(len(self.act)) * self.period_us + self.cols.get("late_us", 0)) / 1e6

    @property
    def averaged(self):
        return "count" in self.cols

    @property
    def act(self):              # carrier: actinic mA held during each sample
        return self.cols["act_mA"].astype(float)

    @property
    def s630(self):
        return calc_signal(self.cols["s_dark"], self.cols["s_lit"])

    @property
    def r630(self):
        return calc_signal(self.cols["r_dark"], self.cols["r_lit"])

    @property
    def F(self):
        return self.s630 / self.r630

    def col(self, name):
        return self.cols[name].astype(float)

    @property
    def w_s(self):              # median time from an edge to the next level's write [s]
        if "w_s" in self.meta:
            return float(self.meta["w_s"])
        w = self.cols.get("w_us", np.empty(0))
        return float(np.median(w[w >= 0])) / 1e6 if np.any(w >= 0) else self.T / 2

    def skip(self, k):
        """The run without its first k samples (e.g. settle periods); the time axis restarts at 0."""
        return Run(self.name, self.levels[k:], self.period_us, self.head,
                   {c: v[k:] for c, v in self.cols.items()}, self.meta)


# ── session ────────────────────────────────────────────────────────────────────────────────
class Ambit:
    """One connected AMBIT and the runs measured on it in this session."""

    def __init__(self, ser, hello, save_dir=None):
        self.ser = ser
        self.name = hello["name"]
        self.fw = hello["fw"]
        self.save_dir = Path(save_dir) if save_dir else None
        self.runs = {}

    def __repr__(self):
        return f"Ambit({self.name!r} on {self.ser.port}, FW {self.fw}, {len(self.runs)} runs)"

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        self.ser.close()

    def measure(self, name, levels, period_us, slots=2, persist=False, repeats=None, out=None,
                farred=None, stop_after_s=None, on_row=None, **meta):
        """Upload `levels`, play them at `period_us`, return the Run (also kept in self.runs).

        repeats / out / farred / stop_after_s / on_row: see run_table (repeats 0 needs
        stop_after_s or on_row). farred needs slots 3 (given as 2 it is raised to 3). An average
        returns per-position means (Run.averaged)."""
        period_us = int(period_us)
        if not MIN_PERIOD_US <= period_us <= MAX_PERIOD_US:
            raise ValueError(f"period {period_us} us outside {MIN_PERIOD_US}..{MAX_PERIOD_US} us")
        if farred and slots != 3:
            slots = 3
        lv = upload_table(self.ser, np.asarray(levels))
        head, cols = run_table(self.ser, period_us, len(lv), slots=slots, persist=persist, repeats=repeats,
                               out=out, farred=farred, stop_after_s=stop_after_s, on_row=on_row)
        reps = 1 if repeats is None else repeats
        expect = len(lv) * reps if reps else head["got"]
        if out == OUT_AVERAGE:
            cols = average_means(cols)
            run = Run(name, lv, period_us, head, cols, meta)
        else:
            run = Run(name, lv[np.arange(head["got"]) % len(lv)], period_us, head, cols, meta)
        stopped = head["rc"] == -24 and head.get("host_stopped")      # rc -24: we stopped it
        if (head["rc"] != 0 and not stopped) or (head["got"] != expect and not stopped):
            print(f"WARNING {name}: rc={head['rc']} got {head['got']}/{expect}")
        if head.get("bad_lines") or (not run.averaged and len(cols.get("act_mA", ())) != head["got"]):
            print(f"WARNING {name}: {head.get('bad_lines')} rows lost in transfer")
        exp_ma = actual_ma(lv) if run.averaged else actual_ma(run.levels)
        if not np.array_equal(cols["act_mA"], exp_ma):
            print(f"WARNING {name}: act_mA differs from the table")
        ext = (f"  x{reps if reps else 'open'} {('store', 'stream', 'average')[out or 0]}"
               + (f"  far-red x{head['fr_reps']} on {100 * head['fr_on']:.1f} %" if farred else "")
               if "repeats" in head else "")
        print(f"{name:14s} n={head['got']:4d} @ {run.fs:7.1f} Hz ({head['got'] * run.T:6.1f} s)  "
              f"writes={head['writes']:4d} ({head['write_min_us']}-{head['write_max_us']} us)  "
              f"guard_late={head['guard_late']}  max_late={head['max_late_us']} us  "
              f"transfer+run {head['host_s']:.1f} s{ext}")
        self.runs[name] = run
        if self.save_dir:
            self.save(run)
        return run

    def save(self, run):
        """Write <yymmdd_HHMMSS>_<name>.csv (all columns) and .json (header, meta, device)."""
        self.save_dir.mkdir(parents=True, exist_ok=True)
        stem = self.save_dir / f"{time.strftime('%y%m%d_%H%M%S')}_{run.name}"
        hdr = list(run.cols)
        np.savetxt(f"{stem}.csv", np.column_stack([run.cols[h] for h in hdr]), fmt="%d", delimiter=",",
                   header=",".join(hdr), comments="")
        Path(f"{stem}.json").write_text(json.dumps({"name": run.name, "period_us": run.period_us,
                                                    "head": run.head, "meta": run.meta,
                                                    "device": self.name, "fw": self.fw},
                                                   indent=1, default=str))

    def lights_off(self):
        """After a persisted run: a 1-sample table at 0 mA switches the actinic off."""
        upload_table(self.ser, [0])
        run_table(self.ser, 1000, 1)

    def floor(self, levels, slots=2, repeats=1, out=OUT_STORE, farred=False, wdelay_us=0):
        """Shortest sample period [µs] the firmware accepts for `levels` with these options."""
        upload_table(self.ser, np.asarray(levels))
        return query_floor(self.ser, 3 if farred else slots, wdelay_us, repeats, out, farred)

    def stream_floor(self, slots=2, farred=False):
        """Shortest sample period [µs] of an open-ended stream: enough for any stream with these
        options (a finite one may go a little faster: its row index has fewer digits)."""
        return self.floor([0], slots, repeats=0, out=OUT_STREAM, farred=farred)

    def stream(self, name, levels, period_us, on_update=None, every_s=1.0, duration_s=None, slots=2,
               farred=False, **meta):
        """Play `levels` over and over as a stream (no sample limit) and return the Run of every sample.

        The rows are read in a background thread; on_update(run_so_far) is called from this thread
        every `every_s` seconds and once at the end (live plots: LiveModulationPlot).
        duration_s: whole tables for at least that long, then the run ends by itself (rc 0).
        None: until the kernel is interrupted (■ / Ctrl+C), which stops the run on the device
        (rc −24) and keeps everything acquired. farred needs slots 3 (raised if given as 2).
        The Run is kept in self.runs (and saved if save_dir is set)."""
        period_us = int(period_us)
        if farred and slots != 3:
            slots = 3
        lv = upload_table(self.ser, np.asarray(levels))
        n = len(lv)
        repeats = 0 if duration_s is None else max(1, math.ceil(duration_s * 1e6 / (n * period_us)))
        buf, stop, res = _RowBuffer(), threading.Event(), {}

        def reader():
            try:
                res["head"], _ = run_table(self.ser, period_us, n, slots=slots, repeats=repeats,
                                           out=OUT_STREAM, farred=bool(farred) or None, on_row=buf.add,
                                           should_stop=stop.is_set, keep_rows=False)
            except BaseException as e:      # re-raised in the caller's thread
                res["error"] = e

        th = threading.Thread(target=reader, name=f"ambit-stream-{name}", daemon=True)
        th.start()
        interrupted = False
        try:
            due = time.monotonic() + every_s
            while th.is_alive():
                time.sleep(0.05)            # interruptible, unlike a join on Windows
                if on_update and time.monotonic() >= due:
                    run = buf.run(name, lv, period_us, {}, meta)
                    if run is not None:
                        on_update(run)
                    # a steady cadence; a redraw slower than every_s just runs back to back
                    due = max(due + every_s, time.monotonic() + 0.05)
        except KeyboardInterrupt:
            interrupted = True
        finally:
            stop.set()                      # whatever happened here, the device must stop
            th.join(timeout=30)
        if th.is_alive():
            raise AmbitError("the stream did not end within 30 s of the stop; try amb.abort()")
        if "error" in res:
            raise res["error"]
        head = res["head"]
        head["interrupted"] = interrupted or head.get("interrupted", False)
        run = buf.run(name, lv, period_us, head, meta)
        if run is None:
            raise AmbitError(f"{name}: no sample arrived (rc={head.get('rc')})")
        if on_update:
            on_update(run)
        expect = n * repeats if repeats else head["got"]
        stopped = head["rc"] == -24 and (head["interrupted"] or head.get("host_stopped"))
        if (head["rc"] != 0 and not stopped) or (head["got"] != expect and not stopped):
            print(f"WARNING {name}: rc={head['rc']} got {head['got']}/{expect}")
        if head.get("bad_lines") or len(run.act) != head["got"]:
            print(f"WARNING {name}: {len(run.act)} rows for {head['got']} samples "
                  f"({head.get('bad_lines')} broken lines)")
        if not np.array_equal(run.cols["act_mA"], actual_ma(run.levels)):
            print(f"WARNING {name}: act_mA differs from the table")
        how = "interrupted" if head["interrupted"] else ("stopped" if stopped else "complete")
        print(f"{name:14s} n={head['got']:6d} @ {run.fs:7.1f} Hz ({head['got'] * run.T:7.1f} s, {how})  "
              f"writes={head['writes']} ({head['write_min_us']}-{head['write_max_us']} us)  "
              f"guard_late={head['guard_late']}  max_late={head['max_late_us']} us  "
              f"rows {head['sink_max_us']} us of {head['sink_us']} us budget"
              + (f"  far-red x{head['fr_reps']} on {100 * head['fr_on']:.1f} %" if farred else ""))
        self.runs[name] = run
        if self.save_dir:
            self.save(run)
        return run

    def fdump(self):
        return fdump(self.ser)

    def abort(self, wait_s=5.0):
        return abort(self.ser, wait_s)


class _RowBuffer:
    """Streamed rows as a growing int64 array: filled by the reader thread (add, as on_row), read
    by the caller's thread (run). Rows below n never change once written and a full array is
    replaced, not resized, so a view handed out stays valid while the stream goes on."""

    def __init__(self, cap=8192):
        self.header, self._a, self.n, self._cap = None, None, 0, cap
        self._lock = threading.Lock()

    def add(self, row):
        with self._lock:
            if self._a is None:
                self.header = list(row)
                self._a = np.empty((self._cap, len(row)), dtype=np.int64)
            elif self.n == len(self._a):
                self._a = np.concatenate([self._a, np.empty_like(self._a)])
            self._a[self.n] = list(row.values())
            self.n += 1
        return False                        # on_row: never asks to stop

    def run(self, name, lv, period_us, head, meta):
        with self._lock:
            if not self.n:
                return None
            a = self._a[:self.n]
        cols = {h: a[:, i] for i, h in enumerate(self.header)}
        return Run(name, lv[cols["idx"] % len(lv)], period_us, head, cols, meta)


def connect(port=None, save_dir=None):
    """Open the AMBIT on `port` (None: probe every serial port with `hello`)."""
    ser, hello = find_ambit(port)
    amb = Ambit(ser, hello, save_dir)
    print(f"Connected to AMBIT '{amb.name}' on {ser.port}, firmware {amb.fw}")
    return amb


# ── sampling plans ─────────────────────────────────────────────────────────────────────────
def _spp_bounds(freq):
    # Samples per sine period allowed by the sample-period limits alone (750 µs .. 60 s).
    spp_max = math.floor(1e6 / (freq * MIN_PERIOD_US) + 1e-9)
    spp_min = max(2, math.ceil(1e6 / (freq * MAX_PERIOD_US) - 1e-9))
    return spp_min, spp_max


@dataclass
class SinePlan:
    f: float            # sine frequency played [Hz]: the request, unless `note` says otherwise
    period_us: int      # sample period
    n: int              # samples in the run
    spp: float          # samples per sine period
    note: str = ""

    @property
    def fs(self):
        return 1e6 / self.period_us

    @property
    def periods(self):
        return self.n / self.spp

    @property
    def duration_s(self):
        return self.n * self.period_us / 1e6

    @property
    def zoh_gain(self):
        # The light is the table held for one sample: its fundamental is sinc(1/spp) of the sine's.
        return float(np.sinc(1 / self.spp))

    @property
    def max_periods(self):
        # (most periods of this frequency in one run, at this many samples per period): at least
        # MIN_SPP_SINE samples per period where the sampling limits allow it.
        spp_min, spp_max = _spp_bounds(self.f)
        spp = max(spp_min, min(MIN_SPP_SINE, spp_max))
        return MAX_SAMPLES // spp, spp

    def __str__(self):
        most, at = self.max_periods
        s = (f"sine {self.f:g} Hz: {self.spp:g} samples/period at {self.period_us} us "
             f"({self.fs:g} Hz sampling), {self.periods:g} periods = {self.n} samples, "
             f"{self.duration_s:g} s\n"
             f"  light staircase fundamental x {self.zoh_gain:.4f}; this frequency allows up to "
             f"{most} periods per run (at {at} samples/period)")
        return s + (f"\n  note: {self.note}" if self.note else "")


def sine_plan(freq, n_periods, fs="best"):
    """Sample period and run length for `n_periods` of a `freq` Hz sine in one run.

    fs="best" uses the whole sample budget: the most samples per sine period that still fit
    n_periods periods into MAX_SAMPLES, at no more than 1333 Hz (MIN_PERIOD_US). It prefers an
    integer-µs period that gives exactly `freq` with a whole number of samples per period, so every
    period plays the same staircase and the record holds whole periods (no leakage). If none
    exists within 10 % of the maximum, it keeps the maximum and moves the frequency onto the
    integer-µs grid (≤ 0.07 %; see `note`).
    fs=<Hz> uses that sampling frequency, rounded to an integer µs period. The run is the whole
    number of samples nearest to n_periods periods.
    """
    if freq <= 0 or n_periods < 1:
        raise ValueError("need freq > 0 and n_periods >= 1")
    spp_min, spp_max = _spp_bounds(freq)
    if spp_max < 2:
        raise ValueError(f"{freq:g} Hz is above {1e6 / (2 * MIN_PERIOD_US):.0f} Hz, the Nyquist limit "
                         f"of the fastest sampling ({1e6 / MIN_PERIOD_US:.0f} Hz)")
    notes = []
    if fs == "best":
        hi = min(MAX_SAMPLES // n_periods, spp_max)
        if hi < spp_min:
            raise ValueError(_infeasible(freq, n_periods, spp_min))
        for spp in range(hi, max(spp_min, math.ceil(0.9 * hi)) - 1, -1):
            p = 1e6 / (freq * spp)
            if abs(p - round(p)) < 1e-6:
                plan = SinePlan(freq, int(round(p)), n_periods * spp, spp)
                break
        else:
            p = int(round(1e6 / (freq * hi)))
            f_grid = 1e6 / (hi * p)
            dev = f_grid / freq - 1
            plan = SinePlan(f_grid, p, n_periods * hi, hi,
                            f"{freq:g} Hz has no integer-us period at {hi} samples/period; "
                            f"playing {f_grid:.6g} Hz ({100 * dev:+.3f} %)" if abs(dev) >= 1e-5 else "")
    else:
        p = int(round(1e6 / fs))
        if not MIN_PERIOD_US <= p <= MAX_PERIOD_US:
            raise ValueError(f"sampling {fs:g} Hz outside {1e6 / MAX_PERIOD_US:.4g}..{1e6 / MIN_PERIOD_US:.0f} Hz")
        spp = 1e6 / (freq * p)
        if spp < 2:
            raise ValueError(f"{freq:g} Hz is above the Nyquist limit ({0.5e6 / p:g} Hz) of {1e6 / p:g} Hz sampling")
        n = int(round(n_periods * spp))
        if n > MAX_SAMPLES:
            raise ValueError(f"{n_periods} periods need {n} samples > {MAX_SAMPLES}: at {1e6 / p:g} Hz "
                             f"sampling at most {int(MAX_SAMPLES // spp)} periods; lower the sampling "
                             f"or the periods")
        if abs(spp - round(spp)) > 1e-6:
            notes.append(f"{spp:.4g} samples per period (not whole): periods play slightly different staircases")
        if abs(n - n_periods * spp) > 1e-6:
            notes.append(f"the run holds {n / spp:.4g} periods (not whole): expect a little leakage")
        plan = SinePlan(freq, p, n, spp if abs(spp - round(spp)) > 1e-6 else int(round(spp)), "; ".join(notes))
    if plan.spp < MIN_SPP_SINE:
        extra = (f"only {plan.spp:g} samples per period: the light is a coarse staircase "
                 f"(fundamental x {plan.zoh_gain:.3f}, images at {plan.fs:g} Hz +- {plan.f:g} Hz)")
        plan.note = "; ".join(x for x in (plan.note, extra) if x)
    return plan


def _infeasible(freq, n_periods, spp_min):
    if spp_min > 2:     # too slow: the sample period would exceed 60 s
        most = MAX_SAMPLES // spp_min
        return (f"{n_periods} periods of {freq:g} Hz ({n_periods / freq / 3600:.3g} h) do not fit one run "
                f"(≤ {MAX_SAMPLES} samples x 60 s = {MAX_SAMPLES * MAX_PERIOD_US / 3.6e9:.1f} h); at most "
                f"{most} period(s) at {spp_min} samples/period; chain persisted runs for more")
    return (f"{n_periods} periods need ≥ 2 samples each; at most {MAX_SAMPLES // 2} periods per run "
            f"({MAX_SAMPLES // MIN_SPP_SINE} with ≥ {MIN_SPP_SINE} samples/period)")


def sweep_period(f, spp_choices=(32, 40, 25, 50, 20, 16, 64, 10, 8)):
    """Integer µs sample period with an integer number of samples per modulation period."""
    P = 1e6 / f
    for spp in spp_choices:
        if abs(P / spp - round(P / spp)) < 1e-9 and MIN_PERIOD_US <= P / spp <= MAX_PERIOD_US:
            return int(round(P / spp)), spp
    raise ValueError(f"no sample period for {f} Hz")


def stream_plan(f, floor_us, spp=None, wave="sine", max_spp=200):
    """(samples per modulation period, sample period [µs], frequency played [Hz]) for streaming a
    one-period table at f Hz: spp × sample period = one modulation period, sample period ≥ floor_us
    (Ambit.stream_floor()).

    spp=None: the most samples per period up to max_spp, preferring (down to 80 % of that) an
    integer-µs sample period, which plays exactly f; otherwise f moves onto the µs grid (printed).
    A sine needs ≥ MIN_SPP_SINE samples per period, a square ≥ 2."""
    if f <= 0:
        raise ValueError("need f > 0")
    min_spp = MIN_SPP_SINE if wave == "sine" else 2
    spp_max = int(1e6 / (f * floor_us) + 1e-9)
    if spp is None:
        if spp_max < min_spp:
            raise ValueError(f"{f:g} Hz with >= {min_spp} samples per period needs <= {1e6 / (f * min_spp):.0f} us "
                             f"per sample, but a stream needs >= {floor_us} us (fastest {wave}: "
                             f"{1e6 / (min_spp * floor_us):.2f} Hz); use a stored or averaged run")
        hi = min(spp_max, max_spp)
        spp = next((k for k in range(hi, max(min_spp, math.ceil(0.8 * hi)) - 1, -1)
                    if abs(1e6 / (f * k) - round(1e6 / (f * k))) < 1e-6), hi)
    elif spp > spp_max:
        raise ValueError(f"{spp} samples per period at {f:g} Hz need {1e6 / (f * spp):.0f} us per sample; "
                         f"a stream needs >= {floor_us} us: at most {spp_max} samples per period")
    period_us = int(round(1e6 / (f * spp)))
    if period_us > MAX_PERIOD_US:
        raise ValueError(f"{period_us} us per sample is above {MAX_PERIOD_US} us: fewer samples per period")
    f_play = 1e6 / (spp * period_us)
    if abs(f_play / f - 1) > 1e-9:
        print(f"note: {f:g} Hz plays as {f_play:.9g} Hz ({spp} samples of {period_us} us: whole us)")
    return spp, period_us, f_play


# ── waveforms ──────────────────────────────────────────────────────────────────────────────
def _t(n, period_us):
    return np.arange(n) * period_us / 1e6


def _check_range(lo, hi):
    if not 0 <= lo < hi <= 255:
        raise ValueError(f"need 0 <= lo < hi <= 255 mA, got lo={lo}, hi={hi}")
    if 0 < lo < 4:
        print(f"note: lo={lo} mA: the LED is off below 4 mA, the lowest on-level")


def to_levels(x, lo=0, hi=MAX_MA):
    """Waveform in [-1, 1] -> levels in [lo, hi] mA, snapped to currents the LED can drive."""
    _check_range(lo, hi)
    return snap_ma(lo + (hi - lo) * (np.asarray(x, dtype=float) + 1) / 2)


def square(f, period_us, n, lo=0, hi=MAX_MA, duty=0.5):
    _check_range(lo, hi)
    spp = 1e6 / (f * period_us)
    if abs(spp - round(spp)) > 1e-9:
        print(f"note: {spp:.3f} samples per period (not an integer): edges jitter by one sample")
    return snap_ma(np.where(((f * _t(n, period_us)) % 1.0) < duty, hi, lo))


def sine(f, period_us, n, lo=0, hi=MAX_MA, phase=0.0):
    """lo..hi mA sine; phase 0 starts at mid-range going up, -pi/2 starts at lo."""
    return to_levels(np.sin(2 * np.pi * f * _t(n, period_us) + phase), lo, hi)


def odd_log_bins(n_tones, max_bin):
    """Log-spaced odd FFT bins 1..max_bin (unique)."""
    b = np.unique(np.round(np.logspace(0, np.log10(max_bin), n_tones * 3)).astype(int) | 1)
    idx = np.unique(np.round(np.linspace(0, len(b) - 1, n_tones)).astype(int))
    return b[idx]


def multisine(bins, period_us, n, lo=0, hi=MAX_MA, phases="minimax", seed=0, tries=400):
    """Equal-amplitude tones on record bins. Returns (levels, tone frequencies [Hz], crest factor)."""
    bins = np.asarray(bins)
    E = np.exp(2j * np.pi * np.outer(bins, np.arange(n)) / n)      # x = Re{e^{jφ} · E}
    m = np.arange(1, len(bins) + 1)
    rng = np.random.default_rng(seed)
    if phases == "schroeder":
        ph = -np.pi * m * (m - 1) / len(bins)
    elif phases == "random":
        ph = rng.uniform(0, 2 * np.pi, len(bins))
    elif phases == "minimax":          # lowest crest factor among `tries` random phase sets
        cand = rng.uniform(0, 2 * np.pi, (tries, len(bins)))
        X = np.real(np.exp(1j * cand) @ E)
        ph = cand[np.argmin(np.max(np.abs(X), axis=1) / np.sqrt(np.mean(X ** 2, axis=1)))]
    else:
        ph = np.zeros(len(bins))
    x = np.real(np.exp(1j * ph) @ E)
    crest = np.max(np.abs(x)) / np.sqrt(np.mean(x ** 2))
    return to_levels(x / np.max(np.abs(x)), lo, hi), bins / (n * period_us / 1e6), crest


def chirp(f0, f1, period_us, n, lo=0, hi=MAX_MA, kind="linear", shape="sine"):
    """Sweep f0 -> f1 over the run. Returns (levels, instantaneous frequency per sample)."""
    t = _t(n, period_us)
    T = n * period_us / 1e6
    if kind == "linear":
        phi = 2 * np.pi * (f0 * t + (f1 - f0) * t ** 2 / (2 * T))
        finst = f0 + (f1 - f0) * t / T
    elif kind == "log":
        k = f1 / f0
        phi = 2 * np.pi * f0 * T * (k ** (t / T) - 1) / np.log(k)
        finst = f0 * k ** (t / T)
    elif kind == "quadratic":
        phi = 2 * np.pi * (f0 * t + (f1 - f0) * t ** 3 / (3 * T ** 2))
        finst = f0 + (f1 - f0) * (t / T) ** 2
    else:
        raise ValueError(kind)
    x = np.sin(phi) if shape == "sine" else np.sign(np.sin(phi) + 1e-12)
    return to_levels(x, lo, hi), finst


# ── analysis ───────────────────────────────────────────────────────────────────────────────
def _wrap(deg):
    return (deg + 180) % 360 - 180


def _light(A, f, run, zoh):
    # Carrier phasor -> phasor of the light the target received (held staircase).
    if not zoh:
        return A
    dly = run.T / 2 - run.w_s
    return A * np.sinc(f * run.T) * np.exp(2j * np.pi * f * dly)


def ls_phasors(t, y, freqs, trend=True):
    """y ≈ c0 [+ c1·(t − mean t)] + Σ Re{X_i e^{j2π f_i t}}  ->  (X_i peak phasors, c0)."""
    t = np.asarray(t, dtype=float)
    cols = [np.ones_like(t)] + ([t - t.mean()] if trend else [])
    for f in freqs:
        cols += [np.cos(2 * np.pi * f * t), np.sin(2 * np.pi * f * t)]
    coef, *_ = np.linalg.lstsq(np.column_stack(cols), np.asarray(y, dtype=float), rcond=None)
    k = 2 if trend else 1
    return coef[k::2] - 1j * coef[k + 1::2], coef[0]


def dark(run, name="leaf"):
    """Dark channel minus its actinic-off level (samples at 0 mA, else the minimum)."""
    y = run.col(name)
    off = run.act == 0
    return y - (np.median(y[off]) if off.any() else y.min())


def lockin(run, f, y=None, harmonics=(1, 2, 3), zoh=True, trend=True):
    """Fit at f·h over the largest whole number of periods -> {h: gain_rel, phase_deg, Y, A, periods}."""
    y = run.F if y is None else np.asarray(y, dtype=float)
    spp = run.fs / f
    n_use = int(round(np.floor(len(y) / spp + 1e-9) * spp))
    if n_use < spp:
        raise ValueError("record shorter than one period")
    t = run.t[:n_use]
    fh = [h * f for h in harmonics]
    A, a0 = ls_phasors(t, run.act[:n_use], fh, trend=False)      # the carrier has no drift
    Y, y0 = ls_phasors(t, y[:n_use], fh, trend=trend)
    A = np.array([_light(Ai, fi, run, zoh) for Ai, fi in zip(A, fh)])
    out = {}
    for i, h in enumerate(harmonics):
        out[h] = {"gain_rel": (abs(Y[i]) / y0) / (abs(A[0]) / a0),
                  "phase_deg": float(_wrap(np.degrees(np.angle(Y[i]) - h * np.angle(A[0])))),
                  "Y": Y[i], "A": A[i], "periods": n_use / spp}
    return out


def tf_multisine(run, freqs, y=None, zoh=True, trend=True):
    y = run.F if y is None else np.asarray(y, dtype=float)
    A, a0 = ls_phasors(run.t, run.act, freqs, trend=False)
    Y, y0 = ls_phasors(run.t, y, freqs, trend=trend)
    A = np.array([_light(Ai, fi, run, zoh) for Ai, fi in zip(A, freqs)])
    return np.asarray(freqs), (Y / y0) / (A / a0)


def tf_chirp(run, f_lo, f_hi, y=None, zoh=True, n_log=24):
    y = run.F if y is None else np.asarray(y, dtype=float)
    a = run.act
    k = np.arange(len(y))
    y_mean = y.mean()
    y = y - np.polyval(np.polyfit(k, y, 1), k)               # drift out before the FFT
    A = np.fft.rfft(a - a.mean()) / a.mean()
    Y = np.fft.rfft(y) / y_mean
    f = np.fft.rfftfreq(len(a), run.T)
    A = _light(A, f, run, zoh)
    band = (f >= f_lo) & (f <= f_hi) & (np.abs(A) > 0.1 * np.abs(A[(f >= f_lo) & (f <= f_hi)]).max())
    edges = np.logspace(np.log10(f_lo), np.log10(f_hi), n_log + 1)
    fc, Hc = [], []
    for e0, e1 in zip(edges[:-1], edges[1:]):
        sel = band & (f >= e0) & (f < e1)
        if sel.sum():
            fc.append(np.sqrt(e0 * e1))
            Hc.append(np.sum(Y[sel] * np.conj(A[sel])) / np.sum(np.abs(A[sel]) ** 2))
    return np.array(fc), np.array(Hc)


def plot_run(run, title=None, spectrum=True):
    t = run.t
    off = run.act == 0
    base = lambda x: np.median(x[off]) if off.any() else np.min(x)
    fig, ax = plt.subplots(4 if spectrum else 3, 1, figsize=(11, 10 if spectrum else 7.5),
                           gridspec_kw={"height_ratios": [1, 1.4, 1, 1.4] if spectrum else [1, 1.4, 1]})
    ax[0].step(t, run.act, where="post", color="k", lw=0.8)
    ax[0].set_ylabel("actinic [mA]")
    ax[0].set_title(title or run.name)
    for name, y in (("F = s630/r630", run.F), ("s630", run.s630), ("r630", run.r630)):
        ax[1].plot(t, y / np.mean(y), lw=0.7, label=name)
    ax[1].set_ylabel("relative to mean")
    ax[1].legend(fontsize=8, ncol=3)
    for name in ("leaf", "s_dark"):
        y = run.col(name)
        ax[2].plot(t, y - base(y), lw=0.7, label=f"{name} (minus actinic-off)")
    ax[2].set_ylabel("dark counts")
    ax[2].set_xlabel("time [s]")
    ax[2].legend(fontsize=8)
    if spectrum:
        f = np.fft.rfftfreq(len(t), run.T)[1:]
        for name, y in (("actinic", run.act), ("F", run.F), ("leaf dark (minus off)", dark(run, "leaf"))):
            Y = np.abs(np.fft.rfft(y - y.mean()))[1:] * 2 / len(y) / np.mean(y)
            ax[3].loglog(f, Y, lw=0.7, label=name)
        ax[3].set_xlabel("frequency [Hz]")
        ax[3].set_ylabel("|X(f)| / mean")
        ax[3].legend(fontsize=8)
    fig.tight_layout()
    plt.show()


def print_lockin(run, f, harmonics=(1, 2, 3)):
    """Lock-in of F, s630, r630 (light reference) and the leaf dark channel (sampled carrier) at f."""
    for label, y, zoh in (("F", run.F, True), ("s630", run.s630, True), ("r630", run.r630, True),
                          ("leaf (dark)", dark(run, "leaf"), False)):
        li = lockin(run, f, y, harmonics, zoh)
        cells = "   ".join(f"h{h}: {d['gain_rel']:.4f} @ {d['phase_deg']:+7.2f}°" for h, d in li.items())
        print(f"  {label:12s} {cells}")


# ── live view ──────────────────────────────────────────────────────────────────────────────
class LiveModulationPlot:
    """Auto-updating view of a modulated stream; pass it as Ambit.stream(on_update=...).

    Left, the last `periods` modulation periods: the actinic LED (the modulation and the lock-in
    reference), r630 (reference channel of the measuring LED), s630 (fluorescence signal) and
    F = s630 / r630. For wave "sine" or "square" each trace is fitted at f over that window —
    gain = its relative modulation / the light's relative modulation, phase in degrees (+ = leads
    the light), as lockin() with zoh=True — written in its panel and kept as a history (right)
    for watching a long run drift. wave=None: traces only.
    Drawn through one IPython display handle, so the figure updates in place in the notebook."""

    KEYS = ("r630", "s630", "F")
    COLORS = {"r630": "C2", "s630": "C1", "F": "C0"}     # same colour in the trace and history panels

    def __init__(self, f, spp, periods=10, wave="sine", title=""):
        from IPython.display import display
        self.f, self.spp, self.periods, self.wave, self.title = f, int(spp), int(periods), wave, title
        self.hist_t, self.hist = [], {k: [] for k in self.KEYS}
        self.last = {}
        self.fig = plt.figure(figsize=(13, 8.5), layout="constrained")
        gs = self.fig.add_gridspec(4, 2, width_ratios=[2.3, 1])
        self.ax = [self.fig.add_subplot(gs[0, 0])]
        self.ax += [self.fig.add_subplot(gs[i, 0], sharex=self.ax[0]) for i in range(1, 4)]
        self.ax_g = self.fig.add_subplot(gs[0:2, 1])
        self.ax_p = self.fig.add_subplot(gs[2:4, 1], sharex=self.ax_g)
        plt.close(self.fig)             # shown through the handle only, not again at the cell's end
        self.handle = display(self.fig, display_id=True)

    def window(self, run):
        """(the last `periods` whole modulation periods of run, index of its first sample)."""
        k = len(run.act)
        w = min(k // self.spp, self.periods) * self.spp or k
        return run.skip(k - w), k - w

    def __call__(self, run):
        sub, k0 = self.window(run)
        t = ((k0 + np.arange(len(sub.act))) * run.period_us + sub.cols["late_us"]) / 1e6
        traces = {"r630": sub.r630, "s630": sub.s630, "F": sub.F}
        li = {}
        if self.wave and len(sub.act) >= self.spp:
            for key, y in traces.items():
                d = lockin(sub, self.f, y, (1,), zoh=True)[1]
                li[key] = (d["gain_rel"], d["phase_deg"])
            if not self.hist_t or t[-1] > self.hist_t[-1]:
                self.hist_t.append(t[-1])
                for key in self.KEYS:
                    self.hist[key].append(li[key])
        self.last = li
        labels = {"r630": "r630\n(reference)", "s630": "s630\n(signal)", "F": "F = s630/r630"}
        for a in self.ax:
            a.clear()
        self.ax[0].step(t, sub.act, where="post", color="k", lw=0.9)
        self.ax[0].set_ylabel("actinic [mA]")
        for a, (key, y) in zip(self.ax[1:], traces.items()):
            a.plot(t, y, lw=0.8, color=self.COLORS[key])
            a.set_ylabel(labels[key])
            if key in li:
                a.text(0.005, 0.96, f"gain {li[key][0]:.4f}   phase {li[key][1]:+.2f}°", transform=a.transAxes,
                       va="top", fontsize=9, bbox=dict(fc="white", alpha=0.8, lw=0))
        self.ax[-1].set_xlabel("time since start [s]")
        late = np.abs(sub.cols["late_us"]).max()
        self.ax[0].set_title(f"{self.title}   —   {len(run.act)} samples, {t[-1]:.1f} s; last "
                             f"{len(sub.act) // self.spp} periods, |late| <= {late} us", fontsize=9)
        self.ax_g.clear()
        self.ax_p.clear()
        if self.hist_t:
            for key in self.KEYS:
                h = np.array(self.hist[key])
                ph = np.degrees(np.unwrap(np.radians(h[:, 1])))    # no ±180° jumps in the history
                self.ax_g.semilogy(self.hist_t, h[:, 0], ".-", ms=3, lw=0.8, color=self.COLORS[key], label=key)
                self.ax_p.plot(self.hist_t, ph, ".-", ms=3, lw=0.8, color=self.COLORS[key], label=key)
            self.ax_g.legend(fontsize=8)
        self.ax_g.set_title(f"gain at {self.f:g} Hz (last {self.periods} periods)", fontsize=9)
        self.ax_p.set_title("phase [deg] (+ = leads the light; unwrapped)", fontsize=9)
        self.ax_p.set_xlabel("time since start [s]")
        self.handle.update(self.fig)
