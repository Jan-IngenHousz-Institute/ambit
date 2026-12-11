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

REPLY BAUD. frun / fdump can answer at a faster baud (FAST_BAUD, handshake "frun_baud:"; the
AMBIT returns to 115200 after the reply), so a stream reaches 1.5 ms per sample instead of
8.3 ms and a stored run's 1999 rows come back in 0.6 s instead of 9 s. connect() checks the
firmware supports it.

REPEATS. Ambit.repeat() plays a table R times back to back (0 = until the kernel is interrupted)
the gapless way when there is one (one stored run, or a stream), else as stored runs of whole
tables with a short gap between them; Repeats holds every sample, each repetition and their mean.

Sections
- firmware limits   MIN_PERIOD_US, MAX_PERIOD_US, MAX_SAMPLES, OUT_*, actual_ma(), snap_ma()
- serial link       open_port, wake, find_ambit, upload_table, run_table, query_floor, fdump, abort
- reply baud        FAST_BAUD, frun_baud_ok() (the handshake itself lives in _collect / run_table)
- session           connect() -> Ambit: run(plan), measure(), repeat(), stream(), floor(),
                    stream_floor(), lights_off(), runs, repeated, fdump(), abort()
- run container     Run: time axis, carrier, s630 / r630 / F, raw columns (or per-position means)
- repeats           Repeats: run (all samples), rep(r), mean(), stack(), per_rep(), gaps_s
- waveforms         square, sine, multisine (+ odd_log_bins), chirp: raw tables
- analysis          ls_phasors, lockin, dark, tf_multisine, tf_chirp, plot_run, print_lockin,
                    print_repeat_lockin
- live views        LiveModulationPlot (one-period tables: last periods + running lock-in),
                    LiveRepeatPlot (any table: last repetition over the mean + per-repetition
                    metrics, e.g. lockin_metrics(f))
- experiments       plan_square / plan_sine / plan_multisine / plan_chirp / plan_sweep (frequency,
                    light offset and amplitude, REPEAT -> the table and sampling with no jitter and
                    the most information per second), amb.run(plan), analyse(result)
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
    """One whole line, or '' if none is complete within the port timeout. Reads whatever the
    driver holds in one call (a fast-baud stream brings ~50 kB/s; pyserial's readline() reads
    byte by byte) and keeps the rest, including half a line, for the next call — a CSV row is
    never split into two broken (dropped) ones."""
    key = id(ser)
    buf = _partial.get(key, b"")
    i = buf.find(b"\n")
    if i < 0:
        buf += ser.read(max(1, ser.in_waiting))
        i = buf.find(b"\n")
        if i < 0:
            _partial[key] = buf
            _baud_watchdog(ser)
            return ""
    _partial[key] = buf[i + 1:]
    ln = buf[:i].decode("ascii", errors="replace").strip()
    if key in _switched and LINE_OK_RE.match(ln):
        del _switched[key]              # the fast reply is readable
    return ln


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
    if ser.baudrate != BAUD:            # a reply that ended badly at the fast baud
        ser.baudrate = BAUD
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
    """Lines until done(line) (included). Follows a fast-baud handshake ("frun_baud:") if one comes;
    the port is back at BAUD when this returns or raises."""
    lines, deadline = [], time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            ln = _readline(ser)
            if ln:
                if _follow_baud(ser, ln):
                    continue
                lines.append(ln)
                if done(ln):
                    return lines
        raise AmbitError(f"timeout after {timeout:.0f} s; last lines: {lines[-3:]}")
    finally:
        _baud_back(ser)


# ── fast reply baud ────────────────────────────────────────────────────────────────────────
# frun / fdump take an optional reply baud: the AMBIT prints "frun_baud: <baud>" at 115200,
# switches, and waits up to 2 s for 'G' at the new speed; the reply follows at that speed and the
# device returns to 115200 after the reply's last line ("frun end" / an ERROR). The host switches
# its port on the announcement and back after the last line. If the 'G' is not heard the device
# answers "ERROR frun_baud <baud>" at 115200 and goes on there (a stream is called off).
FAST_BAUD = 2_000_000           # default reply speed; frun_baud_ok() checks the firmware has it
MAX_REPLY_BAUD = 4_000_000      # do_command.h kReplyBaudMax (CH9102 bridge limit)
BAUD_RE = re.compile(r"frun_baud: (\d+)")
LINE_OK_RE = re.compile(r"(frun|idx,|pos,|ERROR|\d)")   # a reply line read at the right speed
BAUD_ACK_S = 2.5                # the device gives up after 2 s without 'G' and goes back to 115200
_switched = {}                  # id(ser) -> when we switched and sent 'G' (until a good line arrives)


def _follow_baud(ser, ln):
    """True if `ln` was a baud announcement or refusal (handled here, not part of the reply)."""
    m = BAUD_RE.fullmatch(ln)
    if m:
        _partial.pop(id(ser), None)     # nothing else came at 115200 after the announcement
        ser.baudrate = int(m[1])
        ser.write(b"G")
        _switched[id(ser)] = time.monotonic()
        return True
    if ln.startswith("ERROR frun_baud"):
        ser.baudrate = BAUD             # the device went back and goes on at 115200
        _switched.pop(id(ser), None)
        return True
    return False


def _baud_watchdog(ser):
    # 'G' lost: the device answers "ERROR frun_baud" at 115200 and goes on there, which reads as
    # garbage at the fast speed. No readable line within BAUD_ACK_S of the switch -> go back too.
    t = _switched.get(id(ser))
    if t is not None and time.monotonic() - t > BAUD_ACK_S:
        del _switched[id(ser)]
        _partial.pop(id(ser), None)
        ser.baudrate = BAUD


def _baud_back(ser):
    _switched.pop(id(ser), None)
    if ser.baudrate != BAUD:
        time.sleep(0.005)               # the device switches right after flushing its last line
        ser.baudrate = BAUD


def frun_baud_ok(ser, baud=FAST_BAUD):
    """Whether the firmware takes the reply-baud option at `baud`: a frun with period 0 is refused
    while its arguments are parsed and echoes them, `baud=` included; firmware without the
    option ignores the token (and answers BAD COMMAND to the leftover). The firmware takes
    115200 … MAX_REPLY_BAUD."""
    if not BAUD <= baud <= MAX_REPLY_BAUD:
        return False
    wake(ser)
    flush_input(ser)
    ser.write(f"frun,0,2,0,0,1,0,0,{baud}\n".encode("ascii"))
    deadline, ok = time.monotonic() + 1.0, False
    while time.monotonic() < deadline:
        ln = _readline(ser)
        if ln.startswith("ERROR frun"):
            ok = f"baud={baud}" in ln
    flush_input(ser)
    return ok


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


def frun_command(period_us, slots=2, wdelay_us=0, persist=False, repeats=None, out=None, farred=None,
                 baud=None):
    """The frun line. Without repeats/out/farred/baud it is the original call (and gets the original
    reply); an option left at None between given ones is sent empty (= its default)."""
    args = [period_us, slots, wdelay_us, int(bool(persist))]
    opts = [repeats, out, None if farred is None else int(bool(farred)),
            None if baud in (None, BAUD) else int(baud)]
    while opts and opts[-1] is None:
        opts.pop()
    return "frun," + ",".join(str(a) for a in args + ["" if o is None else o for o in opts]) + "\n"


def run_table(ser, period_us, n, slots=2, wdelay_us=0, persist=False, repeats=None, out=None,
              farred=None, stop_after_s=None, on_row=None, should_stop=None, keep_rows=True, baud=None,
              wake_first=True):
    """Play the uploaded table (n levels) and read the result back (≈ 70 bytes per sample).

    repeats: plays of the table (None/1 = once; 0 = until stopped: give stop_after_s or on_row).
    out: OUT_STORE (rows after the run, ≤ 1999 samples), OUT_STREAM (a row per sample as it is
    acquired), OUT_AVERAGE (count and sums per table position). farred: far-red slots on (slots 3).
    baud: reply speed (None = 115200; FAST_BAUD needs a firmware that has it, frun_baud_ok()).
    wake_first=False skips the `hello` round trip (back-to-back runs on a device known to be awake).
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
    timeout = total * period_us / 1e6 + total * 90 / ((baud or BAUD) / 10) + 20
    streaming = out == OUT_STREAM
    idle = 5 + 3 * period_us / 1e6
    if wake_first:
        wake(ser)
    flush_input(ser)
    ser.write(frun_command(period_us, slots, wdelay_us, persist, repeats, out, farred, baud).encode("ascii"))
    t0 = time.monotonic()
    lines, header, stop, last_stop, summary, interrupted = [], None, False, None, False, False
    replied = False
    deadline = t0 + (idle + 10 if streaming else timeout)
    try:
        while time.monotonic() < deadline:
            try:
                now = time.monotonic()
                stop = (stop or (stop_after_s is not None and now - t0 > stop_after_s)
                        or bool(should_stop and should_stop()))
                if stop and not summary and (not streaming and not replied or
                                             streaming and (last_stop is None or now - last_stop > 0.1)):
                    ser.write(b"\n")    # the abort byte: until the reply starts (stream: every 0.1 s)
                    last_stop = now
                ln = _readline(ser)
                if not ln:
                    continue
                replied = True
                if streaming:
                    deadline = time.monotonic() + idle
                if _follow_baud(ser, ln):
                    continue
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
                            lines.append(ln)    # counted as a broken line by parse_block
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
    finally:
        _baud_back(ser)
    head, cols = parse_block(lines)
    head["interrupted"] = interrupted
    head["host_stopped"] = stop
    head["reread"] = 0
    head["baud"] = baud or BAUD
    while not streaming and head["reread"] < 2 and not _complete(head, cols):
        head2, cols2 = fdump(ser, baud)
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


def query_floor(ser, slots=2, wdelay_us=0, repeats=1, out=OUT_STORE, farred=False, baud=None):
    """Shortest period the firmware accepts for these options with the uploaded table (it asks
    for 750 µs and reads floor_us from the refusal; 750 if accepted, and that run then plays).
    A stream's floor depends on the reply baud (its rows must fit the period)."""
    wake(ser)
    flush_input(ser)
    ser.write(frun_command(MIN_PERIOD_US, slots, wdelay_us, False, repeats, out, farred, baud).encode("ascii"))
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


def fdump(ser, baud=None):
    """Print the last run's block again (if a transfer was lost), at `baud` (None = 115200). A
    stream's rows are not kept: only its summary comes back."""
    wake(ser)
    flush_input(ser)
    ser.write(b"fdump\n" if baud in (None, BAUD) else f"fdump,{int(baud)}\n".encode("ascii"))
    return parse_block(_collect(ser, lambda l: l == "frun end", 60))


def abort(ser, wait_s=5.0, baud=FAST_BAUD):
    """Stop a run started elsewhere: send '\\n' (ignored by the console; any byte at any speed
    aborts) until the reply begins, listening at 115200 and then at `baud` (a fast-baud reply)."""
    deadline = time.monotonic() + wait_s
    try:
        for b in (BAUD, baud):
            ser.baudrate = b
            half = min(deadline, time.monotonic() + wait_s / 2)
            while time.monotonic() < half:
                ser.write(b"\n")
                if ser.readline().startswith(b"frun"):
                    return True
        return False
    finally:
        time.sleep(0.3)                 # let the summary finish; the device returns to 115200
        ser.baudrate = BAUD
        flush_input(ser)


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
    def t(self):                # edge times [s] on the fixed grid (t_us: repeats across stored runs)
        if "t_us" in self.cols:
            return self.cols["t_us"] / 1e6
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
        cols = {c: v[k:] for c, v in self.cols.items()}
        if "t_us" in cols and len(cols["t_us"]):
            cols["t_us"] = cols["t_us"] - k * self.period_us
        return Run(self.name, self.levels[k:], self.period_us, self.head, cols, self.meta)


# ── session ────────────────────────────────────────────────────────────────────────────────
class Ambit:
    """One connected AMBIT and the runs measured on it in this session."""

    def __init__(self, ser, hello, save_dir=None, baud=None):
        self.ser = ser
        self.name = hello["name"]
        self.fw = hello["fw"]
        self.save_dir = Path(save_dir) if save_dir else None
        self.baud = baud                # reply speed of frun / fdump (None = 115200)
        self.runs = {}
        self.repeated = {}              # name -> Repeats (repeat())

    def __repr__(self):
        return (f"Ambit({self.name!r} on {self.ser.port}, FW {self.fw}, replies at {self.baud or BAUD} baud, "
                f"{len(self.runs)} runs)")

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
                               out=out, farred=farred, stop_after_s=stop_after_s, on_row=on_row,
                               baud=self.baud)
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
        """Shortest sample period [µs] the firmware accepts for `levels` with these options (a
        stream's floor at this session's reply baud)."""
        upload_table(self.ser, np.asarray(levels))
        return query_floor(self.ser, 3 if farred else slots, wdelay_us, repeats, out, farred, self.baud)

    def stream_floor(self, slots=2, farred=False):
        """Shortest sample period [µs] of an open-ended stream: enough for any stream with these
        options (a finite one may go a little faster: its row index has fewer digits)."""
        return self.floor([0], slots, repeats=0, out=OUT_STREAM, farred=farred)

    def stream(self, name, levels, period_us, on_update=None, every_s=1.0, duration_s=None, slots=2,
               farred=False, **meta):
        """Play `levels` over and over as a stream (no sample limit) and return the Run of every sample.

        on_update(run_so_far) is called every `every_s` seconds and once at the end (live plots:
        LiveModulationPlot). duration_s: whole tables for at least that long, then the run ends by
        itself (rc 0). None: until the kernel is interrupted (■ / Ctrl+C), which stops the run on
        the device (rc −24) and keeps everything acquired. farred needs slots 3 (raised if given
        as 2). Kept in self.runs (and saved if save_dir is set). repeat() is the general form."""
        period_us = int(period_us)
        n = len(np.asarray(levels))
        repeats = 0 if duration_s is None else max(1, math.ceil(duration_s * 1e6 / (n * period_us)))
        rep = self.repeat(name, levels, period_us, repeats, on_update=on_update, every_s=every_s, slots=slots,
                          farred=farred, how="stream", **meta)
        return rep.run

    def repeat(self, name, levels, period_us, repeats=1, on_update=None, every_s=1.0, slots=2, farred=False,
               persist=False, how="auto", report=True, **meta):
        """Play the table `repeats` times back to back (0 = until the kernel is interrupted: ■ /
        Ctrl+C) and return a Repeats: every sample, one Run per repetition, their mean.

        how="auto" picks the way with the smallest gaps between repetitions:
          - n·repeats ≤ 1999: ONE stored run (gapless, any period down to 750 µs);
          - else, a period at or above the stream floor (stream_floor(): 1.5 ms at 2 Mbaud,
            8.3 ms at 115200): ONE stream — gapless, no length limit;
          - else, stored runs of as many whole tables as fit in 1999 samples, back to back: gapless
            inside each run; between runs the actinic stays at the table's last level (persist)
            while the rows come back (0.6 s for 1999 rows at 2 Mbaud) and the next run starts.
            Repeats.gaps_s gives each gap (host clock, ± a few ms).
        how="stream" / "store" force a way. on_update(Repeats so far) is called every `every_s`
        seconds (stored runs: when a new one has come back) and once at the end (LiveRepeatPlot,
        LiveModulationPlot); the runs are read in a background thread, so drawing never delays
        the next repetition. persist: leave the actinic at the last level after the last
        repetition (an interrupted run always goes dark). report=False: no summary line (warnings
        still print). Kept in self.repeated[name], its whole
        record in self.runs[name] (saved if save_dir is set)."""
        period_us = int(period_us)
        if not MIN_PERIOD_US <= period_us <= MAX_PERIOD_US:
            raise ValueError(f"period {period_us} us outside {MIN_PERIOD_US}..{MAX_PERIOD_US} us")
        if repeats < 0:
            raise ValueError("repeats must be >= 0 (0 = until interrupted)")
        if farred and slots != 3:
            slots = 3
        on_update = _guarded_view(on_update)
        lv = upload_table(self.ser, np.asarray(levels))
        n = len(lv)
        if how == "auto":
            if repeats and n * repeats <= MAX_SAMPLES:
                how = "store"
            else:
                floor = query_floor(self.ser, slots, 0, repeats, OUT_STREAM, farred, self.baud)
                how = "stream" if period_us >= floor else "store"
                if how == "store":
                    print(f"{name}: {period_us} us per sample is below the stream floor ({floor} us at "
                          f"{self.baud or BAUD} baud): stored runs of {max(1, MAX_SAMPLES // n)} tables, "
                          f"with a gap between runs")
        if how == "stream":
            rep = self._repeat_stream(name, lv, period_us, repeats, on_update, every_s, slots, farred, persist,
                                      meta)
        elif how == "store":
            rep = self._repeat_store(name, lv, period_us, repeats, on_update, every_s, slots, farred, persist,
                                     meta)
        else:
            raise ValueError(f"how must be 'auto', 'stream' or 'store', not {how!r}")
        if on_update:
            on_update(rep)
        self._report(rep, farred, report)
        self.repeated[name] = rep
        self.runs[name] = rep.run
        if self.save_dir:
            self.save(rep.run)
        return rep

    def run(self, plan, live=True, every_s=1.0, persist=False):
        """Play a plan (plan_square / plan_sine / plan_multisine / plan_chirp: a Repeats with
        rep.plan; plan_sweep: a SweepResult) with a live view; analyse(result) gives gain and
        phase. REPEAT 0 runs until you interrupt the kernel (■ / Ctrl+C). See run_plan()."""
        return run_plan(self, plan, live, every_s, persist)

    def _repeat_stream(self, name, lv, period_us, repeats, on_update, every_s, slots, farred, persist, meta):
        n = len(lv)
        buf, stop, res = _RowBuffer(), threading.Event(), {}

        def reader():
            try:
                res["head"], _ = run_table(self.ser, period_us, n, slots=slots, persist=persist, repeats=repeats,
                                           out=OUT_STREAM, farred=bool(farred) or None, on_row=buf.add,
                                           should_stop=stop.is_set, keep_rows=False, baud=self.baud)
            except BaseException as e:      # re-raised in the caller's thread
                res["error"] = e

        def snapshot(head):
            cols = buf.cols()
            if cols is None:
                return None
            cols["t_us"] = cols["idx"] * period_us + cols["late_us"]
            return Repeats(name, lv, period_us, cols, head, dict(meta), how="stream", planned=repeats)

        th = threading.Thread(target=reader, name=f"ambit-repeat-{name}", daemon=True)
        th.start()
        interrupted = False
        try:
            due = time.monotonic() + every_s
            while th.is_alive():
                time.sleep(0.05)            # interruptible, unlike a join on Windows
                if on_update and time.monotonic() >= due:
                    rep = snapshot({})
                    if rep is not None:
                        on_update(rep)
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
        rep = snapshot(head)
        if rep is None:
            raise AmbitError(f"{name}: no sample arrived (rc={head.get('rc')})")
        return rep

    def _repeat_store(self, name, lv, period_us, repeats, on_update, every_s, slots, farred, persist, meta):
        # The runs go back to back in a worker thread; this thread only draws (on_update), so a slow
        # redraw never widens the gap between runs. Ctrl+C here stops the worker, which aborts the
        # run in progress (its samples so far are kept).
        n = len(lv)
        per_run = max(1, MAX_SAMPLES // n)
        st = {"chunks": [], "starts": [], "heads": [], "done": 0}
        lock, stop, res = threading.Lock(), threading.Event(), {}

        def worker():
            try:
                while not stop.is_set() and (repeats == 0 or st["done"] < repeats):
                    k = per_run if repeats == 0 else min(per_run, repeats - st["done"])
                    last = repeats != 0 and st["done"] + k == repeats
                    t_cmd = time.monotonic()
                    head, cols = run_table(self.ser, period_us, n, slots=slots, persist=persist or not last,
                                           repeats=k, out=OUT_STORE, farred=bool(farred) or None, baud=self.baud,
                                           should_stop=stop.is_set, wake_first=not st["heads"])
                    got = len(cols.get("idx", ()))
                    with lock:
                        st["heads"].append(head)
                        if got:
                            st["starts"].append(t_cmd)
                            st["chunks"].append(cols)
                        st["done"] += got // n
                    if head["rc"] != 0 or got < n * k:
                        break
            except BaseException as e:      # re-raised in the caller's thread
                res["error"] = e

        def snapshot():
            with lock:
                if not st["chunks"]:
                    return None
                return _store_repeats(name, lv, period_us, list(st["chunks"]), list(st["starts"]),
                                      list(st["heads"]), dict(meta), repeats)

        th = threading.Thread(target=worker, name=f"ambit-repeat-{name}", daemon=True)
        th.start()
        interrupted, drawn = False, 0
        try:
            due = time.monotonic() + every_s
            while th.is_alive():
                time.sleep(0.05)            # interruptible, unlike a join on Windows
                if on_update and time.monotonic() >= due and len(st["chunks"]) > drawn:
                    drawn = len(st["chunks"])
                    rep = snapshot()
                    if rep is not None:
                        on_update(rep)
                    due = time.monotonic() + every_s
        except KeyboardInterrupt:
            interrupted = True
        finally:
            stop.set()                      # whatever happened here, the device must stop
            th.join(timeout=60)
        if th.is_alive():
            raise AmbitError("the run did not end within 60 s of the stop; try amb.abort()")
        if "error" in res:
            raise res["error"]
        heads = st["heads"]
        # A clean persisted run left the light on (an aborted or failed one always goes dark): switch
        # it off unless the caller asked for persist and every repetition played.
        left_on = bool(heads) and heads[-1].get("persist") == 1 and heads[-1]["rc"] == 0
        if left_on and (interrupted or not persist or (repeats and st["done"] < repeats)):
            self.lights_off()
        rep = snapshot()
        if rep is None:
            raise AmbitError(f"{name}: no sample arrived (rc={heads[-1]['rc'] if heads else None})")
        rep.head["interrupted"] = interrupted
        return rep

    def _report(self, rep, farred, summary=True):
        h = rep.head
        how = ("interrupted" if h.get("interrupted") else
               "stopped" if h.get("rc") == -24 else "complete" if h.get("rc") == 0 else f"rc {h.get('rc')}")
        planned = rep.planned or "open"
        if rep.how == "stream":
            seq = {2: "sleeps", 1: "WFI"}.get(h.get("quiet"), "busy")
            way = (f"stream, gapless, rows {h.get('sink_max_us')} us of {h.get('sink_us')} us budget, "
                   f"sequence {seq}")
        elif len(rep.gaps_s):
            way = (f"{len(rep.gaps_s) + 1} stored runs, gaps {1e3 * np.median(rep.gaps_s):.0f} ms median "
                   f"({1e3 * np.max(rep.gaps_s):.0f} ms max)")
        else:
            way = "one stored run, gapless"
        if summary:
            print(f"{rep.name:14s} {rep.count} x {rep.n} samples (of {planned}) @ {1e6 / rep.period_us:7.1f} Hz, "
                  f"{rep.t_end_s:.1f} s, {how}; {way}; writes={h.get('writes')} "
                  f"({h.get('write_min_us')}-{h.get('write_max_us')} us) guard_late={h.get('guard_late')} "
                  f"max_late={h.get('max_late_us')} us"
                  + (f"  far-red x{h['fr_reps']} on {100 * h['fr_on']:.1f} %" if farred and "fr_reps" in h else ""))
        got, rows = h.get("got_total", h.get("got")), len(rep.cols["idx"])
        if rep.lost or rep.dropped:
            print(f"WARNING {rep.name}: {rep.lost} of {got} samples lost in transfer ({h.get('bad_lines') or 0} "
                  f"broken lines); the {len(rep.dropped)} repetition(s) they touched are left out, "
                  f"{rep.count} whole ones kept")
        elif got is not None and rows != got:
            print(f"WARNING {rep.name}: {rows} rows for {got} samples")
        if not np.array_equal(rep.cols["act_mA"], actual_ma(rep.levels[rep.cols["idx"] % rep.n])):
            print(f"WARNING {rep.name}: act_mA differs from the table")
        if h.get("rc") not in (0, -24):
            print(f"WARNING {rep.name}: rc={h.get('rc')}")

    def fdump(self):
        return fdump(self.ser, self.baud)

    def abort(self, wait_s=5.0):
        return abort(self.ser, wait_s, self.baud or BAUD)


def _guarded_view(on_update):
    """on_update that cannot end a measurement: its first error is reported and the view stops
    (the run goes on, and the interrupt key still works: KeyboardInterrupt is not caught)."""
    if on_update is None:
        return None
    dead = []

    def call(rep):
        if dead:
            return
        try:
            on_update(rep)
        except Exception as e:      # noqa: BLE001 — a plotting error must not cost the measurement
            dead.append(e)
            print(f"WARNING live view stopped ({type(e).__name__}: {e}); the measurement goes on")
    return call


class _RowBuffer:
    """Streamed rows as a growing int64 array: filled by the reader thread (add, as on_row), read
    by the caller's thread (cols). Rows below n never change once written and a full array is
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

    def cols(self):
        with self._lock:
            if not self.n:
                return None
            a = self._a[:self.n]
        return {h: a[:, i] for i, h in enumerate(self.header)}


def _store_repeats(name, lv, period_us, chunks, starts, heads, meta, planned):
    """Stored runs (each whole tables, idx from 0) -> one Repeats: idx made global, t_us from each
    run's start on the host clock (the device restarts its grid every run)."""
    n = len(lv)
    cols, t_us, gaps, k0 = {}, [], [], 0
    for i, (c, t0) in enumerate(zip(chunks, starts)):
        m = len(c["idx"])
        off = (t0 - starts[0]) * 1e6
        if i:
            gaps.append((t0 - starts[i - 1]) - len(chunks[i - 1]["idx"]) * period_us / 1e6)
        t_us.append(off + c["idx"] * period_us + c["late_us"])
        for key, v in c.items():
            cols.setdefault(key, []).append(v + k0 if key == "idx" else v)
        # whole tables, from the run's own count: a row lost at a run's end must not shift the next
        k0 += -(-max(m, int(c["idx"][-1]) + 1) // n) * n if m else 0
    cols = {key: np.concatenate(v) for key, v in cols.items()}
    cols["t_us"] = np.rint(np.concatenate(t_us)).astype(np.int64)
    head = dict(heads[-1])
    for key in ("writes", "guard_late", "write_errors"):
        head[key] = sum(h.get(key, 0) for h in heads)
    for key in ("max_late_us", "write_max_us"):
        head[key] = max(h.get(key, 0) for h in heads)
    head["write_min_us"] = min(h.get("write_min_us", 0) for h in heads)
    head["got_total"] = sum(h.get("got", 0) for h in heads)
    head["bad_lines"] = sum(h.get("bad_lines", 0) for h in heads)
    return Repeats(name, lv, period_us, cols, head, dict(meta), how="store", planned=planned,
                   gaps_s=np.array(gaps))


# ── repeated tables ────────────────────────────────────────────────────────────────────────
def _whole_repetitions(cols, levels):
    """The rows a Repeats can fold: whole repetitions (plus the one in progress at the end), so
    row r·n + j is position j of the table everywhere downstream (mean, stack, rep).

    The device sends every row in order, but on Windows the USB-serial driver (CH9102 at 2 Mbaud)
    now and then mangles ≈ 0.1 s of a stream when the PC is busy (bench 2026-12-11: one burst in
    5 min, ≈ 90 rows lost, chunks handed over out of order) — a lost row would otherwise shift
    every later row against the table. Rows whose act_mA is not the table's at their idx, whose
    idx does not sit between its neighbours' (pieces of broken rows glued together), or that come
    after a later row are dropped; every repetition touched by a hole, on either side of it, is
    left out (the row before a hole can be a glued row with the right number of fields). Returns
    (cols, samples lost, repetitions left out: their numbers in the run)."""
    idx = cols.get("idx")
    n = len(levels)
    if idx is None or not len(idx):
        return cols, 0, []
    idx = np.asarray(idx, dtype=np.int64)
    act_ok = cols["act_mA"] == actual_ma(levels[np.maximum(idx, 0) % n])
    if act_ok.mean() < 0.99:        # the light did not follow the table (Ambit._report warns): that is
        act_ok[:] = True            # not a transfer fault, and no reason to drop rows
    sane = (idx >= 0) & act_ok
    prev = np.r_[np.int64(-1), idx[:-1]]
    nxt = np.r_[idx[1:], np.iinfo(np.int64).max]
    sane &= (idx > prev) & (idx < nxt)
    if sane.all() and idx[0] == 0 and idx[-1] == len(idx) - 1:
        return cols, 0, []                               # the usual case: every row, in order
    keep = np.nonzero(sane)[0]
    # the USB driver can also hand over a burst of chunks out of order (rows from ≈ 20 back, whole
    # and in sequence among themselves): only rows past every row before them are kept
    ki = idx[keep]
    keep = keep[ki > np.r_[np.int64(-1), np.maximum.accumulate(ki)[:-1]]]
    ki = idx[keep]
    rep_of = ki // n
    bad = set()
    for i in np.nonzero(np.diff(ki) != 1)[0]:
        bad.update(range(int(rep_of[i]), int(rep_of[i + 1]) + 1))
    if len(ki) and ki[0] % n:
        bad.add(int(rep_of[0]))                          # began mid-repetition: its start is lost
    if bad:
        keep = keep[~np.isin(rep_of, sorted(bad))]
    lost = int(ki[-1] + 1 - len(ki)) if len(ki) else len(idx)
    return {c: v[keep] for c, v in cols.items()}, lost, sorted(bad)


class Repeats:
    """A table played back to back (Ambit.repeat). cols holds the samples in order (idx = global
    sample index, t_us = time from the first edge), in whole repetitions: one that lost a sample in
    transfer is left out (lost, dropped), so row r·n + j is always position j of the table.

    run        every sample as one Run (time axis t_us; across stored runs it includes the gaps)
    count      complete repetitions
    rep(r)     repetition r as a Run (r < 0 from the end), time from its first edge
    mean()     per-position mean over the complete repetitions (a Run one table long: floats)
    stack(c)   (count, n) array of a column or of F / s630 / r630, one row per repetition
    per_rep(f) [f(rep(r)) for every complete repetition]
    gaps_s     gap before each stored run after the first (stream / one stored run: empty)"""

    def __init__(self, name, levels, period_us, cols, head, meta, how, planned, gaps_s=None):
        self.name, self.levels, self.period_us = name, np.asarray(levels), int(period_us)
        self.head, self.meta, self.how, self.planned = head, meta, how, planned
        self.cols, self.lost, self.dropped = _whole_repetitions(cols, self.levels)
        self.gaps_s = np.empty(0) if gaps_s is None else np.asarray(gaps_s)
        self.meta.update(n_table=self.n, how=how, planned_repeats=planned,
                         gaps_s=[round(float(g), 4) for g in self.gaps_s],
                         lost_samples=self.lost, dropped_repetitions=self.dropped)

    def __repr__(self):
        return (f"Repeats({self.name!r}: {self.count} x {self.n} samples @ {1e6 / self.period_us:g} Hz, "
                f"{self.how}, {self.t_end_s:.1f} s)")

    @property
    def n(self):
        return len(self.levels)

    @property
    def count(self):
        return len(self.cols["idx"]) // self.n

    @property
    def t_end_s(self):
        return (float(self.cols["t_us"][-1]) + self.period_us) / 1e6 if len(self.cols["t_us"]) else 0.0

    @property
    def run(self):
        k = len(self.cols["idx"])
        return Run(self.name, self.levels[np.arange(k) % self.n], self.period_us, self.head, self.cols, self.meta)

    def rep(self, r):
        if not self.count:
            raise ValueError("no complete repetition yet")
        r = r % self.count if r < 0 else r
        if r >= self.count:
            raise IndexError(f"repetition {r} of {self.count}")
        s = slice(r * self.n, (r + 1) * self.n)
        cols = {c: v[s] for c, v in self.cols.items() if c != "t_us"}
        cols["idx"] = np.arange(self.n)
        return Run(f"{self.name}#{r}", self.levels, self.period_us, self.head, cols, dict(self.meta, rep=r))

    def stack(self, col):
        """(count, n) array of a raw column, or of "F" / "s630" / "r630" / "act", one row per repetition."""
        k = self.count * self.n
        if col in ("F", "s630", "r630", "act"):
            whole = Run(self.name, self.levels[np.arange(k) % self.n], self.period_us, self.head,
                        {c: v[:k] for c, v in self.cols.items()}, self.meta)
            y = getattr(whole, col)
        else:
            y = self.cols[col][:k]
        return np.asarray(y, dtype=float).reshape(self.count, self.n)

    def mean(self):
        """Mean over the complete repetitions, position by position (periodic averaging: noise
        falls as 1/sqrt(count), drift slower than the table does not). A Run one table long."""
        if not self.count:
            raise ValueError("no complete repetition yet")
        k = self.count * self.n
        cols = {}
        for c, v in self.cols.items():
            if c in ("t_us",):
                continue
            a = v[:k].reshape(self.count, self.n)
            if c == "idx":
                cols[c] = np.arange(self.n)
            elif c == "w_us":
                cols[c] = np.median(a, axis=0)
            elif c == "act_mA":
                cols[c] = a[0]
            else:
                cols[c] = a.mean(axis=0)
        return Run(f"{self.name} (mean of {self.count})", self.levels, self.period_us, self.head, cols,
                   dict(self.meta, averaged_reps=self.count))

    def per_rep(self, fn):
        """[fn(rep(r)) for r in range(count)]: e.g. a lock-in per repetition, to watch drift."""
        return [fn(self.rep(r)) for r in range(self.count)]


def link_ok(ser, baud):
    """Whether a reply at `baud` gets through this bridge: an fdump at that speed (header and
    "frun end" even with no run yet). If the bridge cannot do it, the device times out on the
    handshake and goes back to 115200 by itself (≈ 2 s); the port is back at 115200 either way."""
    wake(ser)
    flush_input(ser)
    ser.write(f"fdump,{int(baud)}\n".encode("ascii"))
    try:
        lines = _collect(ser, lambda l: l == "frun end", 4.0)
        return any(l.startswith("frun:") for l in lines)
    except AmbitError:
        _drain_quiet(ser)               # the device sends its reply at 115200 instead (up to ~9 s)
        return False


def _drain_quiet(ser, quiet_s=0.5, max_s=30.0):
    """Discard input until the line has been silent for quiet_s (at most max_s)."""
    ser.baudrate = BAUD
    end, last = time.monotonic() + max_s, time.monotonic()
    while time.monotonic() < end and time.monotonic() - last < quiet_s:
        if ser.read(max(1, ser.in_waiting)):
            last = time.monotonic()
    flush_input(ser)


def connect(port=None, save_dir=None, baud=FAST_BAUD):
    """Open the AMBIT on `port` (None: probe every serial port with `hello`). Replies come at `baud`
    if the firmware supports the fast reply baud (frun_baud_ok) and the bridge carries it
    (link_ok; else 2 Mbaud, then 921600 are tried), otherwise at 115200."""
    ser, hello = find_ambit(port)
    if baud and baud != BAUD:
        if not frun_baud_ok(ser, baud):
            print(f"note: this firmware has no fast reply baud: replies at {BAUD} baud "
                  f"(streams need >= 8.3 ms per sample)")
            baud = None
        else:
            for b in dict.fromkeys(x for x in (baud, 2_000_000, 921_600) if x <= baud):
                if link_ok(ser, b):
                    if b != baud:
                        print(f"note: the serial bridge does not carry {baud} baud; replies at {b}")
                    baud = b
                    break
            else:
                print(f"note: no fast reply baud gets through this bridge: replies at {BAUD} baud")
                baud = None
    amb = Ambit(ser, hello, save_dir, None if baud == BAUD else baud)
    print(f"Connected to AMBIT '{amb.name}' on {ser.port}, firmware {amb.fw}, replies at {amb.baud or BAUD} baud")
    return amb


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
    on = duty * spp
    if spp >= 1 and abs(on - round(on)) > 1e-9:
        print(f"note: the on part is {on:.3f} samples (not an integer): pulse widths differ by one sample")
    # Compare with a tolerance: the cycle phase of a sample on an exact edge lands a hair off it
    # (1.2 % 1.0 = 0.19999999999999996), which put an extra 'on' sample in some periods (41 of 200
    # instead of 40), and 0.9999999999 is the start of the next period, not its end.
    cyc = (f * _t(n, period_us)) % 1.0
    return snap_ma(np.where((cyc < duty - 1e-9) | (cyc > 1 - 1e-9), hi, lo))


def sine(f, period_us, n, lo=0, hi=MAX_MA, phase=0.0):
    """lo..hi mA sine; phase 0 starts at mid-range going up, -pi/2 starts at lo."""
    return to_levels(np.sin(2 * np.pi * f * _t(n, period_us) + phase), lo, hi)


def odd_log_bins(n_tones, max_bin):
    """Up to n_tones odd FFT bins from 1 to max_bin, as close to log-spaced as distinct odd integers
    allow (the nearest odd bin to each log step, pushed up past the one before it)."""
    max_bin = int(max_bin) - (1 - int(max_bin) % 2)
    out = []
    for t in np.logspace(0, np.log10(max(max_bin, 1)), n_tones):
        b = max(int(2 * round((t - 1) / 2) + 1), out[-1] + 2 if out else 1)
        if b > max_bin:
            break
        out.append(b)
    return np.array(out, dtype=int)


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
    """Dark channel minus its actinic-off level: the median of the samples at 0 mA, or with the
    light never off (an offset), the channel extrapolated to 0 mA (straight-line fit on the
    current; the minimum would make the channel's relative modulation look larger than the
    light's)."""
    y = run.col(name)
    off = run.act == 0
    if off.any():
        return y - np.median(y[off])
    if np.ptp(run.act) > 0:
        return y - np.polyfit(run.act, y, 1)[1]
    return y - y.min()


def lockin(run, f, y=None, harmonics=(1, 2, 3), zoh=True, trend=True):
    """Fit at f·h over the largest whole number of periods -> {h: gain_rel, phase_deg, Y, A, periods}.
    Only harmonics below half the sampling rate are fitted (one at or above it is an alias of a lower
    one, or at fs/2 has no sine part: no phase); the others come back as NaN. f itself must be below."""
    y = run.F if y is None else np.asarray(y, dtype=float)
    spp = run.fs / f
    if spp <= 2 + 1e-9:
        raise ValueError(f"{f:g} Hz is at or above half the sampling rate ({run.fs / 2:g} Hz): no phase there")
    n_use = int(round(np.floor(len(y) / spp + 1e-9) * spp))
    if n_use < spp - 1e-6:          # spp = fs / f carries rounding (330.00000000000006 for 330)
        raise ValueError("record shorter than one period")
    t = run.t[:n_use]
    fit = [h for h in harmonics if h * f < run.fs / 2 * (1 - 1e-9)]
    fh = [h * f for h in fit]
    # the light gets the same fit as the response (drift term too): over a few periods that term
    # takes a little of the fundamental, the same share from both, so an instantaneous channel
    # (the leaf) still reads gain 1, phase 0 (fitted without it, 0.991 and +0.7° at 3 periods)
    A, a0 = ls_phasors(t, run.act[:n_use], fh, trend=trend)
    Y, y0 = ls_phasors(t, y[:n_use], fh, trend=trend)
    A = np.array([_light(Ai, fi, run, zoh) for Ai, fi in zip(A, fh)])
    out = {}
    for h in harmonics:
        if h not in fit:
            out[h] = {"gain_rel": float("nan"), "phase_deg": float("nan"), "Y": complex("nan"),
                      "A": complex("nan"), "periods": n_use / spp}
            continue
        i = fit.index(h)
        out[h] = {"gain_rel": (abs(Y[i]) / y0) / (abs(A[0]) / a0),
                  "phase_deg": float(_wrap(np.degrees(np.angle(Y[i]) - h * np.angle(A[0])))),
                  "Y": Y[i], "A": A[i], "periods": n_use / spp}
    return out


def _harm(h, d):
    """One harmonic of a lockin() result as text ("n/a" above half the sampling rate)."""
    if np.isnan(d["gain_rel"]):
        return f"h{h} n/a (≥ fs/2)"
    return f"h{h} {d['gain_rel']:.4f} @ {d['phase_deg']:+7.1f}°"


def tf_multisine(run, freqs, y=None, zoh=True, trend=True):
    y = run.F if y is None else np.asarray(y, dtype=float)
    A, a0 = ls_phasors(run.t, run.act, freqs, trend=trend)       # the same fit for both (lockin)
    Y, y0 = ls_phasors(run.t, y, freqs, trend=trend)
    A = np.array([_light(Ai, fi, run, zoh) for Ai, fi in zip(A, freqs)])
    return np.asarray(freqs), (Y / y0) / (A / a0)


def tf_chirp(run, f_lo, f_hi, y=None, zoh=True, n_log=24):
    y = run.F if y is None else np.asarray(y, dtype=float)
    a = run.act
    k = np.arange(len(y))
    y_mean, a_mean = y.mean(), a.mean()
    # the same straight line out of both before the FFT: the response's drift goes, and the slope a
    # sweep's own table has stays out of both alike (taken out of the response only, it went into
    # the lowest bins: an instantaneous channel read 0.81–1.22 there instead of 1)
    a = a - np.polyval(np.polyfit(k, a, 1), k)
    y = y - np.polyval(np.polyfit(k, y, 1), k)
    A = np.fft.rfft(a) / a_mean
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
        cells = "   ".join(_harm(h, d) for h, d in li.items())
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
        if isinstance(run, Repeats):        # Ambit.repeat() hands its Repeats so far
            run = run.run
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


class LiveRepeatPlot:
    """Auto-updating view of a table played back to back; pass it as Ambit.repeat(on_update=...).

    Left, the LAST complete repetition (thin, coloured) over the MEAN of all of them (black): the
    actinic table, F = s630 / r630, s630 and r630. Right, one point per repetition, one panel each:
    the mean of F and every entry of metrics(run) -> {name: value} (e.g. a lock-in gain and phase;
    phases are unwrapped) — drift, bleaching or adaptation show as a trend. metrics=None: F's mean
    and its modulation (standard deviation / mean). Each repetition is evaluated once. Drawn
    through one IPython display handle, so the figure updates in place in the notebook."""

    TRACES = (("F", "F = s630/r630", "C0"), ("s630", "s630 (signal)", "C1"), ("r630", "r630 (reference)", "C2"))

    def __init__(self, title="", metrics=None, max_points=4000):
        from IPython.display import display
        self.title, self.metrics, self.max_points = title, metrics, max_points
        self.values = []                    # per repetition: {name: value}
        self.fig = plt.figure(figsize=(13, 8.5), layout="constrained")
        gs = self.fig.add_gridspec(4, 2, width_ratios=[2.3, 1])
        self.ax = [self.fig.add_subplot(gs[0, 0])]
        self.ax += [self.fig.add_subplot(gs[i, 0], sharex=self.ax[0]) for i in range(1, 4)]
        self._right = gs[:, 1]
        self.ax_h = None                    # one panel per value, made once the names are known
        plt.close(self.fig)                 # shown through the handle only
        self.handle = display(self.fig, display_id=True)

    def _metrics(self, run):
        if self.metrics:
            return dict(self.metrics(run))
        F = run.F
        return {"F modulation (sd/mean)": float(np.std(F) / np.mean(F))}

    def __call__(self, rep):
        if not rep.count:
            return
        while len(self.values) < rep.count:
            r = rep.rep(len(self.values))
            v = {"F mean": float(np.mean(r.F))}
            v.update(self._metrics(r))
            self.values.append(v)
        last, mean = rep.rep(-1), rep.mean()
        step = max(1, rep.n // self.max_points)       # long tables: plot every step-th sample
        t = np.arange(rep.n)[::step] * rep.period_us / 1e6
        for a in self.ax:
            a.clear()
        self.ax[0].step(t, last.act[::step], where="post", color="k", lw=0.9)
        self.ax[0].set_ylabel("actinic [mA]")
        for a, (key, label, col) in zip(self.ax[1:], self.TRACES):
            a.plot(t, getattr(last, key)[::step], lw=0.6, color=col, alpha=0.8, label=f"repetition {rep.count - 1}")
            if rep.count > 1:
                a.plot(t, getattr(mean, key)[::step], lw=0.9, color="k", label=f"mean of {rep.count}")
            a.set_ylabel(label)
        self.ax[1].legend(fontsize=8, loc="upper right")
        self.ax[-1].set_xlabel("time in the repetition [s]")
        gaps = (f"; gaps {1e3 * np.median(rep.gaps_s):.0f} ms" if len(rep.gaps_s) else "; gapless")
        self.ax[0].set_title(f"{self.title}   —   {rep.count} repetitions ({len(rep.cols['idx'])} samples, "
                             f"{rep.t_end_s:.1f} s){gaps}", fontsize=9)
        names = list(self.values[0])
        if self.ax_h is None:
            sub = self._right.subgridspec(len(names), 1)
            self.ax_h = [self.fig.add_subplot(sub[0])]
            self.ax_h += [self.fig.add_subplot(sub[i], sharex=self.ax_h[0]) for i in range(1, len(names))]
        x = np.arange(len(self.values))
        for i, (a, name) in enumerate(zip(self.ax_h, names)):
            a.clear()
            y = np.array([v[name] for v in self.values], dtype=float)
            if "phase" in name:
                y = np.degrees(np.unwrap(np.radians(y)))
            a.plot(x, y, ".-", ms=4, lw=0.8, color=f"C{i}")
            a.set_title(f"{name} per repetition", fontsize=9)
        self.ax_h[-1].set_xlabel("repetition")
        self.handle.update(self.fig)


def lockin_metrics(f, harmonic=1):
    """metrics(run) for LiveRepeatPlot: F's lock-in gain and phase at f (zoh=True, as print_lockin)."""
    def m(run):
        d = lockin(run, f, run.F, (harmonic,), zoh=True)[harmonic]
        return {f"F gain @ {f:g} Hz": d["gain_rel"], f"F phase @ {f:g} Hz [deg]": d["phase_deg"]}
    return m


def print_repeat_lockin(rep, f, harmonics=(1, 2, 3)):
    """Lock-in of the mean repetition (print_lockin), then F's gain and phase at f over the
    repetitions: mean ± standard deviation (the spread is the noise of one repetition plus drift)."""
    print(f"  mean of {rep.count} repetitions:")
    print_lockin(rep.mean(), f, harmonics)
    if rep.count > 1:
        li = rep.per_rep(lambda r: lockin(r, f, r.F, (1,), zoh=True)[1])
        g = np.array([d["gain_rel"] for d in li])
        ph_m, ph_s = circ_stats([d["phase_deg"] for d in li])
        print(f"  F per repetition: gain {g.mean():.4f} ± {g.std(ddof=1):.4f}, "
              f"phase {ph_m:+.2f} ± {ph_s:.2f}° (n = {rep.count})")


def circ_stats(deg, axis=None):
    """Circular mean (in ±180°) and standard deviation of phases in degrees: a phase near ±180°
    (a response that falls when the light rises) averages to ±180°, not to 0."""
    deg = np.asarray(deg, dtype=float)
    m = np.degrees(np.angle(np.mean(np.exp(1j * np.radians(deg)), axis=axis)))
    d = _wrap(deg - (np.expand_dims(m, axis) if axis is not None else m))
    n = deg.shape[axis] if axis is not None else deg.size
    s = np.sqrt(np.sum(d ** 2, axis=axis) / max(n - 1, 1))
    return m, s


# ── experiments: plan → run → analyse ──────────────────────────────────────────────────────
# The notebook asks for physical settings: a frequency (or a band), the light's OFFSET (the
# light at the bottom of the wave) and AMPLITUDE (how far above it the wave rises: the light spans
# offset … offset + amplitude mA), the wave's own settings, and REPEAT. A plan_* function turns
# them into the table and the sample period that play the request
#
#  1. WITHOUT JITTER: every modulation period is the same whole number of samples (a pulse a whole
#     number of samples; a multisine's tones whole cycles of its table), the sample period is a
#     whole number of µs (the frequency moves ≤ 0.1 % onto that grid when it must; printed), and
#     the repetitions follow each other on one sample grid with no gap: one stored run when they
#     all fit in 1999 samples, else a stream. Stored runs back to back (a gap of ≈ 0.6 s with the
#     light held, every 1999 samples) only when neither can play the request, or prefer="rate".
#
#  2. WITH THE MOST INFORMATION PER SECOND for gain and phase: sampling rate / noise². What the
#     AMBIT does around a sample sets its noise (bench 2026-12-10, constant light, AmbitV003; F sd):
#        stored, ≥ 900 µs per sample (WFI or light sleep through the sequence)   2.0–2.4 %
#        stored, < 900 µs (the core busy-waits through the sequence)            3.7–4.9 %
#        streamed at its 1.5 ms floor (a row goes out during every sample)      2.6–2.8 %
#        streamed at ≥ 2.0 ms (light sleep)                                     2.2–2.4 %
#     so a plan never samples faster than 900 µs (1111 Hz carries 2.4× the information of 750 µs
#     busy-waiting), and one stored run at 900 µs carries ≈ 2.4× what a stream at 1.5 ms does.
#     Timing is not the limit: edges ≤ 7 µs late, the light's write instant sd 3–7 µs.
#
# amb.run(plan) plays it with a live view (REPEAT 0: until you interrupt the kernel) and returns
# a Repeats (rep.plan); analyse(rep) gives the gain and phase, their standard errors and figures.

QUIET_MIN_PERIOD_US = 900       # PAM.cpp fmod_pick_quiet_mode(): WFI from 450 + 150 + 300 µs; below, busy-wait
NOISE_STORE = 1.0               # F noise per sample, relative (table above)
NOISE_STREAM = 1.2              # a stream below its light-sleep floor
NOISE_STREAM_SLEEP = 1.05       # a stream at ≥ floor + STREAM_SLEEP_US (light sleep)
STREAM_SLEEP_US = 500           # PAM.cpp kFmodReadySleepUs − kFmodReadyWfiUs
F_TOL = 1e-3                    # a played frequency may move this much onto the whole-µs grid ...
EXACT_COST = 1.15               # ... but an exact one is taken when it costs ≤ 15 % of the sampling rate
DUTY_TOL = 0.005                # a pulse's duty may move this much (of a period) to whole samples
MIN_SPP_TONE = 4                # samples per period: a square or pulse, a multisine's top tone, a square chirp's top frequency
MIN_CHIRP_CYCLES = 2            # an automatic chirp lasts long enough for this many cycles of its lowest frequency
LIVE_WINDOW_S = 2.0             # live view of a periodic wave: the running lock-in window
CHIRP_BIN_LIGHT = 0.25          # a chirp is analysed where every log bin holds the sweep ≥ this share of the median bin's time
LEAF_MIN_COUNTS = 50            # below this modulation (counts) the leaf check is flagged as noise-limited
ROW_BYTES = 45                  # one stored row on the wire (the gap between back-to-back stored runs)
PERIODIC = ("square", "pulse", "sine")


def limits(amb=None, farred=False):
    """Shortest sample periods [µs] a plan uses — "store": a stored run (never below 900 µs, where
    the AMBIT busy-waits and the samples get noisier), "stream": an open stream at the session's
    reply baud — and that "baud". Asked from the AMBIT once per session; amb=None: the 2 Mbaud
    values without far-red (planning offline)."""
    if amb is None:
        if farred:
            raise ValueError("far-red limits are asked from the AMBIT: give amb=")
        return {"store": QUIET_MIN_PERIOD_US, "stream": 1515, "baud": FAST_BAUD}
    cache = amb.__dict__.setdefault("_limits", {})
    if farred not in cache:
        store = amb.floor([0], repeats=1, out=OUT_STORE, farred=farred)
        cache[farred] = {"store": max(store, QUIET_MIN_PERIOD_US), "stream": amb.stream_floor(farred=farred),
                         "baud": amb.baud or BAUD}
    return dict(cache[farred])


def light_range(offset_ma, amplitude_ma):
    """(lo, hi, notes): the LED currents of a wave from offset_ma up to offset_ma + amplitude_ma."""
    lo, top = float(offset_ma), float(offset_ma) + float(amplitude_ma)
    if amplitude_ma <= 0:
        raise ValueError(f"AMPLITUDE_MA must be > 0 (got {amplitude_ma})")
    if lo < 0 or top > MAX_MA:
        raise ValueError(f"the light would span {lo:g}–{top:g} mA: it needs OFFSET_MA ≥ 0 and "
                         f"OFFSET_MA + AMPLITUDE_MA ≤ {MAX_MA}")
    lo_s, hi_s = int(snap_ma(lo)), int(snap_ma(top))
    if hi_s <= lo_s:
        raise ValueError(f"{lo:g}–{top:g} mA is a single LED current ({lo_s} mA): the LED drives 0 or "
                         f"4–254 mA in 2 mA steps")
    notes = []
    if (lo_s, hi_s) != (lo, top):
        notes.append(f"the LED drives 0 or 4–254 mA in 2 mA steps: the light spans {lo_s}–{hi_s} mA")
    return lo_s, hi_s, notes


def _fit(f, t_min, spp_hi, spp_lo, ok=None, exact=None):
    """(samples per period, sample period [µs], frequency played) with the shortest whole-µs period
    ≥ t_min giving spp_lo ≤ spp ≤ spp_hi whole samples per period (and ok(spp)), the frequency
    within F_TOL. An exact frequency (and exact(spp)) is taken when it costs ≤ EXACT_COST of the
    sampling rate. None if nothing fits."""
    ok = ok or (lambda s: True)
    exact = exact or (lambda s: True)
    spp_hi = min(int(spp_hi), int(1e6 / (f * t_min) + 1e-9))
    spp_lo = max(int(spp_lo), 1)
    best = None
    for spp in range(spp_hi, spp_lo - 1, -1):
        if not ok(spp):
            continue
        T = max(int(t_min), int(round(1e6 / (f * spp))))
        if T > MAX_PERIOD_US:
            return None
        if abs(1e6 / (spp * T) / f - 1) <= F_TOL:
            best = (spp, T, 1e6 / (spp * T))
            break
    if best is None:
        return None
    for also in (exact, lambda s: True):     # exact in every respect first, then the frequency alone
        for spp in range(best[0], spp_lo - 1, -1):
            Te = 1e6 / (f * spp)
            if Te > EXACT_COST * best[1]:
                break
            if Te >= t_min and abs(Te - round(Te)) < 1e-6 and ok(spp) and also(spp):
                return spp, int(round(Te)), float(f)
    return best


@dataclass
class _Way:
    way: str            # "store" (one stored run), "stream", "packs" (stored runs back to back)
    spp: int            # samples per modulation period (periodic) or per table (multisine, chirp)
    period_us: int
    f: float = None     # frequency played (periodic) / base frequency (multisine)
    score: float = 0.0  # information per second: rate / noise² × the time not lost in gaps
    gap_s: float = 0.0  # gap between stored runs (packs)
    short: bool = False # a chirp table too short for its lowest frequency (chosen last)

    @property
    def fs(self):
        return 1e6 / self.period_us


def _way(way, fit, lim):
    spp, T, f, *short = fit
    noise = NOISE_STORE
    if way == "stream":
        noise = NOISE_STREAM_SLEEP if T >= lim["stream"] + STREAM_SLEEP_US else NOISE_STREAM
    w = _Way(way, spp, T, f, (1e6 / T) / noise ** 2, short=bool(short and short[0]))
    if way == "packs":
        rows = (MAX_SAMPLES // spp) * spp
        run_s = rows * T / 1e6
        w.gap_s = 0.13 + rows * ROW_BYTES * 10 / lim["baud"]
        w.score *= run_s / (run_s + w.gap_s)
    return w


def _ways(fit_for, repeat, n_of, lim):
    """The ways a request can be played: fit_for(t_min, n_max) -> fit or None; n_of(fit) = table
    length. Stored runs back to back only when the repetitions do not fit in one."""
    out = []
    if repeat:
        c = fit_for(lim["store"], MAX_SAMPLES // repeat)
        if c:
            out.append(_way("store", c, lim))
    c = fit_for(lim["stream"], MAX_SAMPLES)
    if c:
        out.append(_way("stream", c, lim))
    c = fit_for(lim["store"], MAX_SAMPLES)
    if c and (not repeat or n_of(c) * repeat > MAX_SAMPLES):
        out.append(_way("packs", c, lim))
    return out


def _choose(ways, prefer):
    if prefer not in ("gapless", "rate"):
        raise ValueError(f"prefer must be 'gapless' or 'rate', not {prefer!r}")
    pool = ([w for w in ways if w.way != "packs"] if prefer == "gapless" else []) or ways
    return max([w for w in pool if not w.short] or pool, key=lambda w: w.score)


WAY_TEXT = {"store": "one stored run: no gap", "stream": "one stream: no gap",
            "packs": "stored runs back to back"}


@dataclass
class Plan:
    """What amb.run() plays: `levels` (one event: a modulation period, a multisine table or a
    chirp) at `period_us`, REPEAT events back to back the `way` chosen. print(plan) says what and
    why; plan.preview() draws the light."""
    name: str
    wave: str                   # square, pulse, sine, multisine, chirp
    levels: np.ndarray
    period_us: int
    repeat: int                 # events back to back (0 = until the kernel is interrupted)
    way: str                    # store / stream / packs
    lo: int
    hi: int
    f: float = None             # periodic: frequency played; multisine: base frequency (bin 1)
    spp: int = None             # periodic: samples per period
    duty: float = None          # square / pulse: the duty played
    tones: np.ndarray = None    # multisine: tone frequencies
    bins: np.ndarray = None     # multisine: tone bins (odd multiples of f)
    crest: float = None         # multisine crest factor
    band: tuple = None          # chirp: (f_start, f_end); analysed in analysis_band
    kind: str = None            # chirp law
    shape: str = None           # chirp shape
    farred: bool = False
    asked: dict = field(default_factory=dict)
    ways: list = field(default_factory=list)
    notes: list = field(default_factory=list)

    @property
    def fs(self):
        return 1e6 / self.period_us

    @property
    def n(self):
        return len(self.levels)

    @property
    def event_s(self):
        return self.n * self.period_us / 1e6

    @property
    def chosen(self):
        return next(w for w in self.ways if w.way == self.way)

    @property
    def analysis_band(self):
        """Chirp: the band analysed. Within 1.5 × the lowest … the highest / 1.2 Hz, it starts at the
        log bin (24 over that span, as tf_chirp) from which every bin up holds the sweep for ≥
        CHIRP_BIN_LIGHT of the median bin's time (the light a bin gets is the time spent in it),
        and not below the table's first DFT line. A log chirp spends equal time per octave and keeps
        its whole span; a linear one hurries through its low end (≈ 10 % of the median's light in
        its lowest bins: noisy and open to slow drift), so it starts higher."""
        if self.band is None:
            return None
        lo, hi = sorted(self.band)
        lo, hi = lo * 1.5, hi / 1.2
        _, finst = chirp(self.band[0], self.band[1], self.period_us, self.n, kind=self.kind, shape=self.shape)
        edges = np.logspace(np.log10(lo), np.log10(hi), 25)
        dwell = np.histogram(finst, edges)[0].astype(float)
        weak = np.nonzero(dwell < CHIRP_BIN_LIGHT * np.median(dwell))[0]
        start = int(weak[-1]) + 1 if len(weak) else 0
        if start >= len(dwell):
            start = 0
        return max(float(edges[start]), 1e6 / (self.n * self.period_us)), hi

    @property
    def title(self):
        light = f"{self.lo}→{self.hi} mA"
        if self.wave in ("square", "pulse"):
            return f"{self.wave} {self.f:.6g} Hz, {100 * self.duty:.3g} % on, {light}"
        if self.wave == "sine":
            return f"sine {self.f:.6g} Hz, {light}"
        if self.wave == "multisine":
            return f"multisine {self.tones[0]:.4g}–{self.tones[-1]:.4g} Hz, {len(self.tones)} tones, {light}"
        return f"{self.kind} chirp ({self.shape}) {self.band[0]:g}→{self.band[1]:g} Hz in {self.event_s:.3g} s, {light}"

    @property
    def meta(self):
        """JSON-friendly description saved with the run."""
        m = {"wave": self.wave, "lo_mA": self.lo, "hi_mA": self.hi, "way": self.way, "asked": self.asked}
        for k in ("f", "spp", "duty", "crest", "kind", "shape"):
            if getattr(self, k) is not None:
                m[k] = float(getattr(self, k)) if isinstance(getattr(self, k), (float, np.floating)) else getattr(self, k)
        if self.tones is not None:
            m.update(tones=[float(x) for x in self.tones], bins=[int(b) for b in self.bins])
        if self.band is not None:
            m["band"] = [float(x) for x in self.band]
        return m

    def __repr__(self):
        w = self.chosen
        L = [self.title]
        if self.wave in PERIODIC:
            sh = f", {int(round(self.duty * self.spp))} on" if self.wave != "sine" else ""
            exact = (f"plays exactly {self.f:.6g} Hz" if abs(self.f / self.asked["freq"] - 1) < 1e-12 else
                     f"plays {self.f:.7g} Hz ({100 * (self.f / self.asked['freq'] - 1):+.3f} %: whole µs)")
            L.append(f"  sampling   {self.fs:.1f} Hz: {self.spp} samples of {self.period_us} µs per period{sh}; "
                     f"every period identical; {exact}")
            event = "periods"
        elif self.wave == "multisine":
            L.append(f"  tones      {', '.join(f'{x:.4g}' for x in self.tones)} Hz (odd multiples of "
                     f"{self.f:.6g} Hz; crest factor {self.crest:.2f})")
            L.append(f"  sampling   {self.fs:.1f} Hz: a table of {self.n} samples of {self.period_us} µs "
                     f"= one period of {self.f:.6g} Hz; the top tone gets {self.n / self.bins[-1]:.1f} samples per period")
            event = "tables"
        else:
            f_top = max(self.band)
            L.append(f"  sampling   {self.fs:.1f} Hz: {self.n} samples of {self.period_us} µs; "
                     f"{1e6 / (self.period_us * f_top):.1f} samples per period at {f_top:g} Hz, "
                     f"{self.event_s * min(self.band):.2g} cycles' time at {min(self.band):g} Hz; "
                     f"analysed {self.analysis_band[0]:.3g}–{self.analysis_band[1]:.3g} Hz")
            event = "sweeps"
        if self.repeat:
            total = self.repeat * self.event_s
            L.append(f"  REPEAT {self.repeat:<4d}{event} back to back = {total:.1f} s, {WAY_TEXT[self.way]}"
                     + (f" (≈ {w.gap_s:.2f} s gap every {MAX_SAMPLES // self.n} {event})" if self.way == "packs" else ""))
        else:
            L.append(f"  REPEAT 0   {event} back to back until you interrupt the kernel (■), {WAY_TEXT[self.way]}"
                     + (f" (≈ {w.gap_s:.2f} s gap every {MAX_SAMPLES // self.n} {event})" if self.way == "packs" else ""))
        for o in self.ways:
            if o is not w:
                why = (f", but a sweep of only {o.spp * o.period_us / 1e6:.2g} s" if o.short else
                       f", but gaps of ≈ {o.gap_s:.2f} s (prefer='rate')" if o.way == "packs" else "")
                L.append(f"  instead    {WAY_TEXT[o.way]} at {o.fs:.0f} Hz: gain/phase errors "
                         f"×{math.sqrt(w.score / o.score):.2f} in the same time{why}")
        L += [f"  note       {n}" for n in self.notes]
        return "\n".join(L)

    __str__ = __repr__

    def preview(self, events=None):
        """Draw the light of one event (two periods of a periodic wave): what amb.run() plays."""
        k = events or (2 if self.wave in PERIODIC else 1)
        lv = np.tile(self.levels, k)
        t = np.arange(len(lv) + 1) * self.period_us / 1e6
        fig, ax = plt.subplots(figsize=(11, 2.4))
        ax.stairs(lv, t, color="k", lw=0.9, baseline=None)
        if len(lv) <= 120:
            ax.plot(t[:-1], lv, ".", ms=4, color="C3", label="one sample each")
            ax.legend(fontsize=8, loc="upper right")
        ax.set(xlabel="time [s]", ylabel="actinic [mA]", ylim=(-5, MAX_MA + 10),
               title=f"{self.title}: {k} {'period' if self.wave in PERIODIC else 'event'}{'s' * (k > 1)} of the light")
        fig.tight_layout()
        plt.show()


def _plan_periodic(wave, freq, offset_ma, amplitude_ma, repeat, amb, farred, prefer, name, spp_lo, ok=None,
                   exact=None, loose=None, **asked):
    freq, repeat = float(freq), int(repeat)
    if freq <= 0:
        raise ValueError("the frequency must be > 0")
    if repeat < 0:
        raise ValueError("REPEAT must be ≥ 0 (0 = until you interrupt the kernel)")
    lo, hi, notes = light_range(offset_ma, amplitude_ma)
    lim = limits(amb, farred)

    def ways(okf):
        return _ways(lambda t, n: _fit(freq, t, n, spp_lo, okf, exact), repeat, lambda c: c[0], lim)

    ws = ways(ok)
    if not ws and loose is not None:
        ws = ways(loose)
    if not ws:
        fast = int(1e6 / (spp_lo * lim["store"]))
        raise ValueError(f"{freq:g} Hz is too fast for a {wave}: it needs ≥ {spp_lo} samples per period and the "
                         f"AMBIT samples at ≤ {1e6 / lim['store']:.0f} Hz (≤ {fast} Hz)")
    best = _choose(ws, prefer)
    return Plan(name or f"{wave}_{freq:g}Hz", wave, None, best.period_us, repeat, best.way, lo, hi, f=best.f,
                spp=best.spp, farred=farred, asked=dict(freq=freq, offset_ma=offset_ma, amplitude_ma=amplitude_ma,
                                                        repeat=repeat, **asked), ways=ws, notes=notes)


def plan_square(freq, offset_ma, amplitude_ma, repeat, duty=0.5, amb=None, farred=False, prefer="gapless",
                name=None):
    """Square wave (duty 0.5) or pulse train: the light at offset + amplitude for `duty` of every
    period, at offset for the rest, starting with the pulse. REPEAT = periods back to back (0 =
    until you interrupt the kernel). Every period is the same whole number of samples and the pulse
    a whole number of them (the duty moves ≤ 0.5 % of a period to get there; printed).
    amb: the connected AMBIT (its limits); prefer="rate" allows gaps for a faster sampling."""
    if not 0 < duty < 1:
        raise ValueError(f"DUTY must be between 0 and 1 (got {duty})")

    def loose(s):
        return 1 <= round(duty * s) <= s - 1

    def ok(s):
        return loose(s) and abs(round(duty * s) / s - duty) <= DUTY_TOL

    def exact(s):
        return abs(duty * s - round(duty * s)) < 1e-9

    wave = "square" if duty == 0.5 else "pulse"
    # ≥ 4 samples per period: at 2 a square is the Nyquist frequency, whose phase cannot be measured
    # (the fit's sine part is all zeros), and a 50 % square needs an even count
    p = _plan_periodic(wave, freq, offset_ma, amplitude_ma, repeat, amb, farred, prefer, name, MIN_SPP_TONE, ok,
                       exact, loose, duty=duty)
    on = int(round(duty * p.spp))
    p.levels = np.array([p.hi] * on + [p.lo] * (p.spp - on))
    p.duty = on / p.spp
    if abs(p.duty - duty) > 1e-9:
        p.notes.append(f"duty {duty:g} plays as {p.duty:.4g} ({on} of {p.spp} samples on)")
    return p


def plan_sine(freq, offset_ma, amplitude_ma, repeat, amb=None, farred=False, prefer="gapless", name=None):
    """Sine from offset (its bottom) to offset + amplitude (its top), starting at mid-range going up.
    REPEAT = periods back to back (0 = until you interrupt the kernel). Every period is the same
    staircase of ≥ 8 whole samples (the light is the table held for one sample: analyse() corrects
    for that hold)."""
    p = _plan_periodic("sine", freq, offset_ma, amplitude_ma, repeat, amb, farred, prefer, name, MIN_SPP_SINE)
    k = np.arange(p.spp)
    p.levels = snap_ma(p.lo + (p.hi - p.lo) * (np.sin(2 * np.pi * k / p.spp) + 1) / 2)
    if (p.hi - p.lo) / 2 < 20:
        p.notes.append(f"only {(p.hi - p.lo) // 2 + 1} LED currents between {p.lo} and {p.hi} mA: a coarse "
                       f"staircase (harmonics); a larger AMPLITUDE_MA is smoother")
    return p


def plan_multisine(f_lo, f_hi, offset_ma, amplitude_ma, repeat, n_tones=10, phases="minimax", amb=None,
                   farred=False, prefer="gapless", name=None):
    """Equal-amplitude tones from f_lo to f_hi, log-spaced on ODD multiples of the base frequency
    f_lo: the table is one period of f_lo, so every tone completes whole cycles in it and the
    repetitions join seamlessly (even multiples, and odd ones left empty, then show the response's
    distortion). The shortest table that holds f_lo leaves the most room for a fast sampling; the top
    tone keeps ≥ 4 samples per period. phases: "minimax" (lowest crest factor of a few hundred random
    sets: the most modulation per tone), "schroeder", "random", "zero". REPEAT = tables back to back."""
    repeat = int(repeat)
    if not 0 < f_lo < f_hi:
        raise ValueError("need 0 < F_LOW < F_HIGH")
    if repeat < 0:
        raise ValueError("REPEAT must be ≥ 0 (0 = until you interrupt the kernel)")
    lo, hi, notes = light_range(offset_ma, amplitude_ma)
    lim = limits(amb, farred)
    n_lo = math.ceil(MIN_SPP_TONE * f_hi / f_lo - 1e-9)
    if n_lo > MAX_SAMPLES:
        raise ValueError(f"F_HIGH / F_LOW ≤ {MAX_SAMPLES // MIN_SPP_TONE}: the table (one period of F_LOW, "
                         f"≤ {MAX_SAMPLES} samples) must give the top tone ≥ {MIN_SPP_TONE} samples per period")
    ws = _ways(lambda t, n: _fit(f_lo, t, n, n_lo), repeat, lambda c: c[0], lim)
    if not ws:
        raise ValueError(f"{f_lo:g}–{f_hi:g} Hz does not fit: the top tone needs ≤ "
                         f"{1e6 / (MIN_SPP_TONE * f_hi):.0f} µs per sample")
    best = _choose(ws, prefer)
    N, T, f0 = best.spp, best.period_us, best.f
    b_max = int(min(f_hi / f0 * (1 + 1e-9), N / MIN_SPP_TONE))
    b_max -= 1 - b_max % 2
    bins = odd_log_bins(n_tones, max(b_max, 1))
    if len(bins) < n_tones:
        notes.append(f"only {len(bins)} odd multiples of {f0:.4g} Hz fit up to {f_hi:g} Hz: {len(bins)} tones")
    levels, tones, crest = multisine(bins, T, N, lo, hi, phases)
    if abs(f0 / f_lo - 1) > 1e-12:
        notes.append(f"base frequency {f0:.6g} Hz ({100 * (f0 / f_lo - 1):+.3f} % from F_LOW: whole µs)")
    return Plan(name or f"multisine_{phases}", "multisine", levels, T, repeat, best.way, lo, hi, f=f0,
                tones=tones, bins=bins, crest=crest, farred=farred,
                asked=dict(f_lo=f_lo, f_hi=f_hi, n_tones=n_tones, phases=phases, offset_ma=offset_ma,
                           amplitude_ma=amplitude_ma, repeat=repeat), ways=ws, notes=notes)


def plan_chirp(f_start, f_end, offset_ma, amplitude_ma, repeat, kind="log", shape="sine", duration_s=None,
               amb=None, farred=False, prefer="gapless", name=None):
    """A sweep from f_start to f_end (kind "linear": equal time per Hz, "log": equal time per octave,
    "quadratic"; shape "sine", or "square": a bang-bang chirp whose edges fall on the sample grid),
    one table per sweep, REPEAT sweeps back to back (0 = until you interrupt the kernel). The
    sampling is as fast as the way allows while the top frequency keeps ≥ 8 samples per period (4
    for a square chirp); the sweep fills the table at that rate, and is stretched (slower sampling)
    to give at least 2 cycles' time at the lowest frequency when the top frequency allows.
    duration_s fixes the length instead. Analysed from 1.5 × the lowest to the highest / 1.2 Hz, from
    higher up where the sweep puts too little light into the low bins (Plan.analysis_band)."""
    repeat = int(repeat)
    if kind not in ("linear", "log", "quadratic") or shape not in ("sine", "square"):
        raise ValueError("KIND: 'linear', 'log' or 'quadratic'; SHAPE: 'sine' or 'square'")
    if min(f_start, f_end) <= 0 or f_start == f_end:
        raise ValueError("need two different frequencies > 0")
    if repeat < 0:
        raise ValueError("REPEAT must be ≥ 0 (0 = until you interrupt the kernel)")
    lo, hi, notes = light_range(offset_ma, amplitude_ma)
    lim = limits(amb, farred)
    f_bot, f_top = sorted((float(f_start), float(f_end)))
    min_spp = MIN_SPP_SINE if shape == "sine" else MIN_SPP_TONE
    t_top = min(int(1e6 / (min_spp * f_top)), MAX_PERIOD_US)      # ≤ 60 s per sample (firmware)

    def fit_for(t_min, n_max):
        if n_max < 64 or t_top < t_min:
            return None
        if duration_s:
            T = max(t_min, math.ceil(duration_s * 1e6 / n_max))
            return None if T > t_top else (int(round(duration_s * 1e6 / T)), T, None)
        T = min(max(t_min, math.ceil(MIN_CHIRP_CYCLES / f_bot * 1e6 / n_max)), t_top)
        return n_max, T, None, n_max * T / 1e6 * f_bot < MIN_CHIRP_CYCLES * (1 - 1e-9)

    ws = _ways(fit_for, repeat, lambda c: c[0], lim)
    if not ws:
        why = (f"{f_top:g} Hz needs ≤ {t_top} µs per sample ({min_spp} per period) but the AMBIT needs ≥ "
               f"{lim['store']} µs" if t_top < lim["store"] else
               f"DURATION_S = {duration_s:g} s needs > {MAX_SAMPLES} samples at ≤ {t_top} µs: ≤ "
               f"{MAX_SAMPLES * t_top / 1e6:.2f} s")
        raise ValueError(f"chirp {f_start:g}→{f_end:g} Hz does not fit: {why}")
    best = _choose(ws, prefer)
    N, T = best.spp, best.period_us
    levels, _ = chirp(f_start, f_end, T, N, lo, hi, kind=kind, shape=shape)
    if N * T / 1e6 * f_bot < MIN_CHIRP_CYCLES:
        # the lowest start that fits: the top frequency's samples per period, or ≤ 60 s per sample
        f_fit = max(f_top * min_spp, 1e6 / MAX_PERIOD_US) * MIN_CHIRP_CYCLES / MAX_SAMPLES
        notes.append(f"{N * T / 1e6:.3g} s is {N * T / 1e6 * f_bot:.2g} cycles' time at {f_bot:g} Hz: the "
                     f"low end is poorly resolved; narrow the band ({f_fit:.3g}–{f_top:g} Hz fits "
                     f"{MIN_CHIRP_CYCLES} cycles) or chain sine plans")
    if shape == "square":
        notes.append("a square chirp's edges fall on the sample grid: each period is ± one sample long")
    plan = Plan(name or f"chirp_{kind}_{shape}", "chirp", levels, T, repeat, best.way, lo, hi, band=(f_start, f_end),
                kind=kind, shape=shape, farred=farred,
                asked=dict(f_start=f_start, f_end=f_end, kind=kind, shape=shape, duration_s=duration_s,
                           offset_ma=offset_ma, amplitude_ma=amplitude_ma, repeat=repeat), ways=ws, notes=notes)
    a, b = plan.analysis_band
    if a >= b:
        raise ValueError(f"chirp {f_start:g}→{f_end:g} Hz: a sweep of {N * T / 1e6:.3g} s resolves nothing below "
                         f"{a:.3g} Hz, the whole band is below that; start higher or chain sine plans")
    return plan


# ── stepped sweep ──────────────────────────────────────────────────────────────────────────
@dataclass
class SweepPlan:
    """One square plan per frequency (settle + periods periods, back to back), REPEAT whole sweeps."""
    points: list
    repeat: int
    settle: int
    periods: int

    @property
    def sweep_s(self):
        return sum(p.repeat * p.event_s for p in self.points)

    def __repr__(self):
        p0 = self.points[0]
        L = [f"stepped square sweep, {len(self.points)} frequencies, {100 * p0.asked['duty']:.3g} % on, "
             f"{p0.lo}→{p0.hi} mA: {self.settle} settle + {self.periods} analysed periods per point "
             f"(one sweep ≈ {(f'{self.sweep_s:.0f}' if self.sweep_s >= 10 else f'{self.sweep_s:.2g}')} s of light; REPEAT {self.repeat or '0 = until ■'})",
             f"  {'asked [Hz]':>10s} {'plays [Hz]':>12s} {'sampling':>11s} {'samples/per':>12s}  way"]
        for p in self.points:
            L.append(f"  {p.asked['freq']:10g} {p.f:12.7g} {p.fs:9.1f} Hz {p.spp:12d}  {WAY_TEXT[p.way]}")
        notes = sorted({n for p in self.points for n in p.notes})
        L += [f"  note       {n}" for n in notes]
        return "\n".join(L)

    __str__ = __repr__


def plan_sweep(freqs, offset_ma, amplitude_ma, repeat=1, periods=6, settle=1, duty=0.5, amb=None, farred=False,
               prefer="gapless"):
    """A Bode sweep: per frequency a square (plan_square) of settle + periods periods; the settle
    periods are not analysed. REPEAT = whole sweeps (0 = until you interrupt the kernel)."""
    pts = [plan_square(f, offset_ma, amplitude_ma, settle + periods, duty=duty, amb=amb, farred=farred,
                       prefer=prefer, name=f"sweep_{f:g}Hz") for f in freqs]
    return SweepPlan(pts, int(repeat), int(settle), int(periods))


@dataclass
class SweepResult:
    plan: SweepPlan
    sweeps: list            # per complete sweep: [(f, F gain, F phase, leaf gain, leaf phase)] per point
    reps: dict              # the last sweep's Repeats per frequency
    interrupted: bool = False


def _sweep_point(rep, p, settle):
    sub = rep.run.skip(settle * p.spp)
    F1 = lockin(sub, p.f, sub.F, (1,), zoh=True)[1]
    L1 = lockin(sub, p.f, dark(sub, "leaf"), (1,), zoh=False)[1]
    return p.f, F1["gain_rel"], F1["phase_deg"], L1["gain_rel"], L1["phase_deg"]


def bode_stats(sweeps):
    """(sweeps, points, [f, F gain, F phase, leaf gain, leaf phase]) -> mean and sd per point; the
    phases circular (F sits near ±180°: it falls when the light rises) and unwrapped along f."""
    b = np.array(sweeps, dtype=float)
    m, s = b.mean(axis=0), (b.std(axis=0, ddof=1) if len(b) > 1 else np.zeros_like(b[0]))
    for c in (2, 4):
        m[:, c], s[:, c] = circ_stats(b[:, :, c], axis=0)
        m[:, c] = np.degrees(np.unwrap(np.radians(m[:, c])))
    return m, s


def draw_bode(fig, sweeps, partial=None, title=""):
    """Mean ± sd of the complete sweeps (and the points of a sweep in progress, open markers)."""
    for a in fig.axes:          # clearing a shared log axis while its twin is still log resets it to
        a.set_xscale("linear")  # (0, 1) and warns: go linear first
    fig.clear()
    ax = fig.subplots(2, 1, sharex=True)
    ax[0].set_xscale("log")
    if sweeps:
        m, s = bode_stats(sweeps)
        ax[0].errorbar(m[:, 0], m[:, 1], s[:, 1], fmt="o-", capsize=3, color="C0", label="F")
        ax[0].errorbar(m[:, 0], m[:, 3], s[:, 3], fmt="s--", capsize=3, color="C1", label="leaf dark (the light itself)")
        ax[1].errorbar(m[:, 0], m[:, 2], s[:, 2], fmt="o-", capsize=3, color="C0", label="F (light reference, zoh)")
        ax[1].errorbar(m[:, 0], m[:, 4], s[:, 4], fmt="s--", capsize=3, color="C1", label="leaf dark (sampled carrier)")
    if partial:
        q = np.array(partial, dtype=float)
        ax[0].plot(q[:, 0], q[:, 1], "o", mfc="none", color="C0", label="sweep in progress")
        ax[0].plot(q[:, 0], q[:, 3], "s", mfc="none", color="C1")
        ax[1].plot(q[:, 0], q[:, 2], "o", mfc="none", color="C0")
        ax[1].plot(q[:, 0], q[:, 4], "s", mfc="none", color="C1")
    ax[0].set(yscale="log", ylabel="gain (relative / relative)",
              title=f"{title} — mean ± sd of {len(sweeps)} sweep(s)")
    ax[1].set(ylabel="phase [deg]", xlabel="modulation frequency [Hz]")
    for a in ax:
        if a.get_legend_handles_labels()[0]:
            a.legend(fontsize=8)
    fig.tight_layout()


def run_sweep(amb, sp, live=True):
    """Play a SweepPlan: REPEAT sweeps (0 = until you interrupt the kernel); the actinic stays at its
    last level between points (persist) and goes off at the end. Returns a SweepResult."""
    from IPython.display import display
    sweeps, reps, stopped = [], {}, False
    title = f"stepped square sweep — AMBIT {amb.name}"
    fig = handle = None
    if live:
        fig = plt.figure(figsize=(9, 7))
        plt.close(fig)
        handle = display(fig, display_id=True)
    t0 = time.monotonic()
    try:
        while not stopped and (sp.repeat == 0 or len(sweeps) < sp.repeat):
            bode = []
            for p in sp.points:
                for attempt in range(3):    # a point that lost a sample in transfer is played again
                    rep = amb.repeat(p.name, p.levels, p.period_us, p.repeat, persist=True, report=False,
                                     how="stream" if p.way == "stream" else "store", **p.meta)
                    if rep.head.get("interrupted") or rep.count >= p.repeat or rep.head.get("rc") not in (0, None):
                        break
                    print(f"{p.name}: {rep.lost} samples lost in transfer, played again")
                rep.plan = p
                reps[p.f] = rep
                if rep.head.get("interrupted") or rep.count < p.repeat:
                    stopped = True
                    break
                bode.append(_sweep_point(rep, p, sp.settle))
                if live:
                    draw_bode(fig, sweeps, bode, title)
                    handle.update(fig)
            if stopped:
                print(f"interrupted during sweep {len(sweeps) + 1}: it is not used")
                break
            sweeps.append(bode)
            print(f"sweep {len(sweeps)} done ({time.monotonic() - t0:.0f} s): {len(bode)} points")
            if live:
                draw_bode(fig, sweeps, None, title)
                handle.update(fig)
    except KeyboardInterrupt:
        stopped = True
        print(f"interrupted after {len(sweeps)} complete sweep(s)")
    finally:
        amb.lights_off()
    return SweepResult(sp, sweeps, reps, stopped)


# ── run ────────────────────────────────────────────────────────────────────────────────────
def tone_metrics(tones):
    """metrics(run) for LiveRepeatPlot: F's transfer function at a multisine's tones."""
    def m(run):
        _, H = tf_multisine(run, tones)
        return {"F |H| mean over tones": float(np.mean(np.abs(H))),
                "F phase median over tones [deg]": float(np.degrees(np.median(np.angle(H))))}
    return m


def chirp_metrics(lo, hi):
    """metrics(run) for LiveRepeatPlot: F's transfer function from a chirp, lo–hi Hz."""
    def m(run):
        _, H = tf_chirp(run, lo, hi)
        return {"F |H| mean (log bins)": float(np.mean(np.abs(H))),
                "F phase median [deg]": float(np.degrees(np.median(np.angle(H))))}
    return m


def live_view(plan):
    """The live figure for a plan: periodic waves the last LIVE_WINDOW_S seconds with a running
    lock-in (LiveModulationPlot); multisines and chirps the last repetition over the mean with one
    point per repetition (LiveRepeatPlot)."""
    if plan.wave in PERIODIC:
        periods = max(2, int(round(LIVE_WINDOW_S * plan.f)))
        return LiveModulationPlot(plan.f, plan.spp, periods, wave="sine" if plan.wave == "sine" else "square",
                                  title=plan.title)
    if plan.wave == "multisine":
        return LiveRepeatPlot(plan.title, tone_metrics(plan.tones))
    return LiveRepeatPlot(plan.title, chirp_metrics(*plan.analysis_band))


def run_plan(amb, plan, live=True, every_s=1.0, persist=False):
    """Play a plan: REPEAT events back to back the plan's way, with a live view (REPEAT 0: until you
    interrupt the kernel, ■ / Ctrl+C: the AMBIT stops, the light goes off, everything is kept).
    Returns the Repeats with rep.plan set (a SweepPlan: run_sweep, a SweepResult)."""
    if isinstance(plan, SweepPlan):
        return run_sweep(amb, plan, live)
    view = live_view(plan) if live and plan.repeat != 1 else None
    rep = amb.repeat(plan.name, plan.levels, plan.period_us, plan.repeat, on_update=view, every_s=every_s,
                     farred=plan.farred, persist=persist, how="stream" if plan.way == "stream" else "store",
                     **plan.meta)
    rep.plan = plan
    return rep


# ── analyse ────────────────────────────────────────────────────────────────────────────────
CHANNELS = (("F", lambda r: r.F, True), ("s630", lambda r: r.s630, True), ("r630", lambda r: r.r630, True),
            ("leaf (dark)", lambda r: dark(r, "leaf"), False))


def _part(run, a, b):
    """Samples a … b−1 of a run, on its own time axis."""
    return Run(run.name, run.levels[a:b], run.period_us, run.head, {c: v[a:b] for c, v in run.cols.items()},
               run.meta)


def analyse(res, block_s=2.0, show=True):
    """Gain and phase of what amb.run() measured, with standard errors and figures (by wave)."""
    if isinstance(res, SweepResult):
        out = analyse_sweep(res, show)
        if res.reps:
            p = next(iter(res.reps.values())).plan
            _leaf_note(next(iter(res.reps.values())).run, p.lo, p.hi)
        return out
    wave = res.plan.wave
    if wave in PERIODIC:
        out = analyse_periodic(res, block_s, show=show)
    elif wave == "multisine":
        out = analyse_multisine(res, show)
    else:
        out = analyse_chirp(res, show)
    _leaf_note(res.run, res.plan.lo, res.plan.hi)
    return out


def _leaf_note(run, lo, hi):
    """The leaf dark channel is the light check only when it sees the light well: with nothing in
    front of the head it gets a few counts (AmbitV003, office: ≈ 7 counts over 0–254 mA, 2.4 counts
    noise per sample), its relative gain divides by that small level and swings with any baseline
    drift (a sweep point read 0.46 ± 1.6 there; on the reference paper two-level waves from 0 mA read
    0.996–1.006, waves with many levels 0.94–0.98: FREQ_RESPONSE_BENCH.md §1d)."""
    a, y = run.act, run.col("leaf")
    if len(y) < 10 or np.ptp(a) <= 0:
        return
    fit = np.polyfit(a, y, 1)
    span = abs(fit[0]) * (hi - lo)
    if span < LEAF_MIN_COUNTS:
        noise = np.std(y - np.polyval(fit, a))
        print(f"note: the leaf (dark) channel sees only {span:.0f} counts of the light ({noise:.1f} counts of noise "
              f"per sample): its gain/phase check is noise-limited here (nothing in front of the head?)")


def _head_line(rep):
    p, h = rep.plan, rep.head
    end = "interrupted" if h.get("interrupted") else "complete" if h.get("rc") == 0 else f"rc {h.get('rc')}"
    gaps = (f", {len(rep.gaps_s)} gaps of {1e3 * np.median(rep.gaps_s):.0f} ms" if len(rep.gaps_s) else ", no gap")
    lost = (f"; {rep.lost} samples lost in transfer: {len(rep.dropped)} repetitions left out" if rep.dropped else "")
    return (f"{p.title}: {rep.count} x {rep.n} samples at {p.fs:.1f} Hz, {rep.t_end_s:.1f} s ({end}{gaps}{lost})")


def analyse_periodic(rep, block_s=2.0, harmonics=(1, 2, 3), show=True):
    """Lock-in over every complete period at once (with a drift term) for F, s630, r630 and the
    leaf dark channel (the timing check: gain ≈ 1, phase ≈ 0°); ± = standard error from the spread
    of blocks of ≈ block_s seconds (whole periods). Figure: the mean period (± sd over periods) and
    F's gain and phase per block over the run."""
    p = rep.plan
    k = rep.count
    if not k:
        raise ValueError("no complete period was measured")
    whole = _part(rep.run, 0, k * rep.n)
    ppb = max(1, int(round(block_s * p.f)))
    nb = k // ppb
    out = {"f": p.f, "periods": k, "fs": p.fs, "blocks": nb, "channels": {}}
    print(_head_line(rep))
    print(f"lock-in over all {k} periods (gain = relative modulation / the light's; phase + = leads the light; "
          f"± = standard error over {nb} blocks of {ppb} period{'s' * (ppb > 1)}):")
    t_blk, blocks = [], {}
    for label, get, zoh in CHANNELS:
        li = lockin(whole, p.f, get(whole), harmonics, zoh)
        g, ph = li[1]["gain_rel"], li[1]["phase_deg"]
        g_se = ph_se = float("nan")
        if nb >= 2:
            bl = []
            for i in range(nb):
                part = _part(whole, i * ppb * rep.n, (i + 1) * ppb * rep.n)
                bl.append(lockin(part, p.f, get(part), (1,), zoh)[1])
            gb = np.array([d["gain_rel"] for d in bl])
            phb = np.array([d["phase_deg"] for d in bl])
            g_se = gb.std(ddof=1) / math.sqrt(nb)
            ph_se = circ_stats(phb)[1] / math.sqrt(nb)
            blocks[label] = (gb, phb)
        out["channels"][label] = {"gain": g, "gain_se": g_se, "phase_deg": ph, "phase_se": ph_se,
                                  **{f"h{h}": (li[h]["gain_rel"], li[h]["phase_deg"]) for h in harmonics if h != 1}}
        harm = "   ".join(_harm(h, li[h]) for h in harmonics if h != 1)
        print(f"  {label:12s} gain {g:.5f} ± {g_se:.5f}   phase {ph:+8.2f} ± {ph_se:.2f}°   {harm}")
    if nb >= 2:                     # block mid-times on the run's clock (a left-out repetition is a gap)
        t_blk = whole.t[np.minimum(((np.arange(nb) + 0.5) * ppb * rep.n).astype(int), len(whole.t) - 1)]
    out["block_t_s"], out["blocks_F"] = t_blk, blocks.get("F")
    if not show:
        return out
    fig = plt.figure(figsize=(13, 8), layout="constrained")
    gs = fig.add_gridspec(4, 2, width_ratios=[1.6, 1])
    ax = [fig.add_subplot(gs[0, 0])]
    ax += [fig.add_subplot(gs[i, 0], sharex=ax[0]) for i in range(1, 4)]
    t = np.arange(rep.n) * p.period_us / 1e3
    ax[0].stairs(p.levels, np.append(t, rep.n * p.period_us / 1e3), color="k", lw=0.9, baseline=None)
    ax[0].set_ylabel("actinic [mA]")
    ax[0].set_title(f"{p.title}: mean of {k} periods (band ± 1 sd over periods)", fontsize=9)
    for a, (key, label, col) in zip(ax[1:], (("F", "F = s630/r630", "C0"), ("s630", "s630", "C1"),
                                             ("r630", "r630", "C2"))):
        y = rep.stack(key)
        m, s = y.mean(axis=0), y.std(axis=0)
        a.plot(t, m, color=col, lw=1)
        a.fill_between(t, m - s, m + s, color=col, alpha=0.2, lw=0)
        a.set_ylabel(label)
    ax[-1].set_xlabel("time in the period [ms] (sample k at its edge)")
    if nb >= 2:
        gb, phb = blocks["F"]
        a1, a2 = fig.add_subplot(gs[0:2, 1]), fig.add_subplot(gs[2:4, 1])
        a1.plot(t_blk, gb, ".-", ms=3, lw=0.8)
        a1.axhline(out["channels"]["F"]["gain"], color="k", lw=0.8, ls="--", label="all periods")
        a1.set_title(f"F gain at {p.f:.4g} Hz per block of {ppb * rep.n * p.period_us / 1e6:.2g} s", fontsize=9)
        a1.legend(fontsize=8)
        a2.plot(t_blk, np.degrees(np.unwrap(np.radians(phb))), ".-", ms=3, lw=0.8, color="C3")
        a2.set_title("F phase [deg] per block (+ = leads the light; unwrapped)", fontsize=9)
        a2.set_xlabel("time since start [s]")
    plt.show()
    return out


def analyse_multisine(rep, show=True):
    """Transfer function at the tones from the mean table (periodic average: noise falls as
    1/√count, tones keep their amplitude), ± = standard error from the spread over repetitions; F
    and the leaf dark channel (the timing check). Figure: gain, phase, and the spectrum of F
    (excited vs non-excited bins: noise floor and distortion)."""
    p = rep.plan
    if not rep.count:
        raise ValueError("no complete table was measured")
    mean = rep.mean()
    _, H = tf_multisine(mean, p.tones)
    _, HL = tf_multisine(mean, p.tones, y=dark(mean, "leaf"), zoh=False)
    g_se = ph_se = np.full(len(p.tones), np.nan)
    if rep.count >= 2:
        Hs = np.array(rep.per_rep(lambda r: tf_multisine(r, p.tones)[1]))
        g_se = np.abs(Hs).std(axis=0, ddof=1) / math.sqrt(rep.count)
        ph_se = circ_stats(np.degrees(np.angle(Hs)), axis=0)[1] / math.sqrt(rep.count)
    ph = np.degrees(np.unwrap(np.angle(H)))
    phl = np.degrees(np.angle(HL))
    print(_head_line(rep))
    print(f"transfer function at the tones (mean of {rep.count} tables; ± = standard error over the tables):")
    print(f"  {'f [Hz]':>8s}  {'F gain':>17s}  {'F phase':>17s}  {'leaf gain':>9s}  {'leaf phase':>10s}")
    for i, f in enumerate(p.tones):
        print(f"  {f:8.4g}  {abs(H[i]):.5f} ± {g_se[i]:.5f}  {ph[i]:+8.2f} ± {ph_se[i]:5.2f}°  {abs(HL[i]):9.4f}  "
              f"{phl[i]:+9.2f}°")
    out = {"tones": p.tones, "H": H, "gain_se": g_se, "phase_se": ph_se, "H_leaf": HL}
    if not show:
        return out
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    ax[0].errorbar(p.tones, np.abs(H), g_se, fmt="o-", capsize=3, label="F")
    ax[0].plot(p.tones, np.abs(HL), "x--", label="leaf dark")
    ax[0].set(xscale="log", yscale="log", xlabel="Hz", title="|H| = relative modulation / the light's")
    ax[1].errorbar(p.tones, ph, ph_se, fmt="o-", capsize=3, label="F")
    ax[1].plot(p.tones, phl, "x--", label="leaf dark")
    ax[1].set(xscale="log", xlabel="Hz", title="phase [deg] (+ = leads the light; F unwrapped)")
    r = mean
    k = np.arange(len(r.F))
    Y = np.abs(np.fft.rfft(r.F - np.polyval(np.polyfit(k, r.F, 1), k))) * 2 / len(r.F) / r.F.mean()
    A = np.abs(np.fft.rfft(r.act - r.act.mean())) * 2 / len(r.act) / r.act.mean()
    fax = np.fft.rfftfreq(len(r.F), r.T)
    top = min(len(fax) - 1, int(p.bins[-1] * 1.3) + 2)
    other = np.setdiff1d(np.arange(1, top), p.bins)
    ax[2].semilogy(fax[other], Y[other], ".", ms=3, color="0.6", label="F, non-excited bins")
    ax[2].semilogy(fax[p.bins], Y[p.bins], "o", label="F, tones")
    ax[2].semilogy(fax[p.bins], A[p.bins], "k^", label="light, tones")
    ax[2].set(xlabel="Hz", ylabel="|X| / mean", title=f"spectra of the mean of {rep.count} tables")
    for a in ax:
        a.legend(fontsize=7)
    fig.suptitle(p.title, fontsize=10)
    fig.tight_layout()
    plt.show()
    return out


def analyse_chirp(rep, show=True):
    """Transfer function from the mean sweep (log-binned FFT ratio over the analysis band), ± =
    standard error from the spread over sweeps; F and the leaf dark channel. A chirp never lets a
    slowly adapting response reach a periodic steady state: the result depends on sweep rate and
    direction; stepped sines/squares are the reference for the slow band."""
    p = rep.plan
    if not rep.count:
        raise ValueError("no complete sweep was measured")
    lo_b, hi_b = p.analysis_band
    mean = rep.mean()
    f, H = tf_chirp(mean, lo_b, hi_b)
    fl, HL = tf_chirp(mean, lo_b, hi_b, y=dark(mean, "leaf"), zoh=False)
    g_se = ph_se = np.full(len(f), np.nan)
    if rep.count >= 2:
        Hs = [tf_chirp(rep.rep(r), lo_b, hi_b)[1] for r in range(rep.count)]
        if all(len(h) == len(f) for h in Hs):
            Hs = np.array(Hs)
            g_se = np.abs(Hs).std(axis=0, ddof=1) / math.sqrt(rep.count)
            ph_se = circ_stats(np.degrees(np.angle(Hs)), axis=0)[1] / math.sqrt(rep.count)
    ph = np.degrees(np.unwrap(np.angle(H)))
    print(_head_line(rep))
    print(f"transfer function {lo_b:.3g}–{hi_b:.3g} Hz from the mean of {rep.count} sweeps "
          f"({len(f)} log bins; ± = standard error over the sweeps):")
    for i in range(0, len(f), max(1, len(f) // 8)):
        print(f"  {f[i]:8.3g} Hz   F gain {abs(H[i]):.5f} ± {g_se[i]:.5f}   phase {ph[i]:+8.2f} ± {ph_se[i]:.2f}°   "
              f"leaf gain {abs(HL[i]):.4f} @ {np.degrees(np.angle(HL[i])):+.2f}°")
    out = {"f": f, "H": H, "gain_se": g_se, "phase_se": ph_se, "f_leaf": fl, "H_leaf": HL}
    if not show:
        return out
    fig = plt.figure(figsize=(14, 6.5), layout="constrained")
    gs = fig.add_gridspec(2, 2, width_ratios=[1.4, 1])
    a0 = fig.add_subplot(gs[0, 0])
    a1 = fig.add_subplot(gs[1, 0], sharex=a0)
    t = mean.t
    a0.step(t, mean.act, where="post", color="k", lw=0.7)
    a0.set(ylabel="actinic [mA]", title=f"{p.title}: mean of {rep.count} sweeps")
    a1.plot(t, mean.F, lw=0.6, color="C0")
    a1.set(ylabel="F = s630/r630", xlabel="time in the sweep [s]")
    a2, a3 = fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, 1])
    a2.errorbar(f, np.abs(H), g_se, fmt="o-", ms=3, capsize=2, label="F")
    a2.plot(fl, np.abs(HL), "x--", ms=3, label="leaf dark")
    a2.set(xscale="log", yscale="log", title="|H| (log bins)")
    a3.errorbar(f, ph, ph_se, fmt="o-", ms=3, capsize=2, label="F")
    a3.plot(fl, np.degrees(np.angle(HL)), "x--", ms=3, label="leaf dark")
    a3.set(xscale="log", xlabel="Hz", title="phase [deg] (+ = leads; F unwrapped)")
    for a in (a2, a3):
        a.legend(fontsize=7)
    plt.show()
    return out


def analyse_sweep(res, show=True):
    """Bode table and plot: mean ± sd over the complete sweeps (F and the leaf dark channel)."""
    if not res.sweeps:
        print("no complete sweep")
        return None
    m, s = bode_stats(res.sweeps)
    n = len(res.sweeps)
    print(f"stepped square sweep: {n} complete sweep(s){' (interrupted after)' if res.interrupted else ''}; "
          f"mean ± sd over sweeps")
    print(f"  {'f [Hz]':>8s}   {'F gain':>17s}  {'F phase':>17s}  {'leaf gain':>17s}  {'leaf phase':>16s}")
    sd = (lambda v, fmt: f"± {v:{fmt}}") if n > 1 else (lambda v, fmt: "± " + "n/a".rjust(len(f"{v:{fmt}}")))
    for r, e in zip(m, s):
        print(f"  {r[0]:8.4g}   {r[1]:.5f} {sd(e[1], '.5f')}  {r[2]:+8.2f} {sd(e[2], '5.2f')}°  {r[3]:.4f} "
              f"{sd(e[3], '.4f')}  {r[4]:+7.2f} {sd(e[4], '5.2f')}°")
    if show:
        fig = plt.figure(figsize=(9, 7))
        draw_bode(fig, res.sweeps, None, "stepped square sweep")
        plt.show()
    return {"mean": m, "sd": s, "sweeps": n}
