"""Host side of the AMBIT actinic-modulation verbs (fwav / frun / fdump)."""
from __future__ import annotations

import re
import time
import zlib

import numpy as np
import serial

BAUD = 115200
CHUNK = 96                 # do_command.h FMOD_CHUNK_MAX
MAX_SAMPLES = 1999         # PAM.h FMOD_MAX_SAMPLES
HELLO_RE = re.compile(r"NEW\s+(?P<name>.*?)\s+Ready(?:\s+FW:(?P<fw>\S+))?")
ROW_RE = re.compile(r"-?\d+(?:,-?\d+)+")


class AmbitError(RuntimeError):
    pass


# Transfer bookkeeping, for a test report: lines that arrived broken, and stored/averaged replies
# re-read with fdump because a row was missing or broken.
stats = {"bad_lines": 0, "rereads": 0}
_partial = {}


def _readline(ser):
    """One whole line from the port, or '' if none is complete yet. pyserial's timeout covers the
    whole readline() call, so a host that falls behind can get half a line back; the half is kept
    until its newline arrives, instead of turning one CSV row into two broken ones."""
    buf = _partial.pop(id(ser), b"") + ser.readline()
    if buf and not buf.endswith(b"\n"):
        _partial[id(ser)] = buf
        return ""
    return buf.decode("ascii", errors="replace").strip()


def flush_input(ser):
    ser.reset_input_buffer()
    _partial.pop(id(ser), None)


def open_port(device, timeout=0.2):
    ser = serial.Serial()
    ser.port = device
    ser.baudrate = BAUD
    ser.timeout = timeout
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


def wake(ser, tries=4, wait=1.0):
    """`hello` until it answers: the first bytes after an idle period can be eaten by the
    light-sleep wake, and a reply also latches the TEXT host (no sleep for 2 min)."""
    for _ in range(tries):
        flush_input(ser)
        ser.write(b"hello\n")
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            m = HELLO_RE.search(_readline(ser))
            if m:
                return m
    raise AmbitError("no reply to hello")


def _collect(ser, done, timeout):
    lines, deadline = [], time.monotonic() + timeout
    while time.monotonic() < deadline:
        ln = _readline(ser)
        if not ln:
            continue
        lines.append(ln)
        if done(ln):
            return lines
    raise AmbitError(f"timeout after {timeout:.0f} s; last lines: {lines[-3:]}")


def upload_table(ser, levels):
    """Send a table of actinic levels (protocol mA 0..255, 0..3 = off) in 96-level chunks,
    each acknowledged; verify the device's running CRC-32 against zlib."""
    lv = np.asarray(levels)
    if lv.ndim != 1 or not 1 <= len(lv) <= MAX_SAMPLES:
        raise ValueError(f"table must be 1..{MAX_SAMPLES} levels, got shape {lv.shape}")
    if np.any(lv < 0) or np.any(lv > 255):
        raise ValueError("levels must be 0..255")
    lv = np.rint(lv).astype(np.uint8)
    n = len(lv)
    wake(ser)
    reply = ""
    for off in range(0, n, CHUNK):
        chunk = lv[off:off + CHUNK].tobytes()
        ser.write(f"fwav,{n},{off},{chunk.hex()}\n".encode("ascii"))
        reply = _collect(ser, lambda l: l.startswith("fwav:") or l.startswith("ERROR"), 3.0)[-1]
        if reply.startswith("ERROR"):
            raise AmbitError(f"upload refused at offset {off}: {reply}")
    m = re.search(r"filled=(\d+) crc=([0-9a-f]+)", reply)
    if int(m[1]) != n or int(m[2], 16) != zlib.crc32(lv.tobytes()):
        raise AmbitError(f"table mismatch after upload: {reply} (expected crc {zlib.crc32(lv.tobytes()):08x})")
    return lv


OUT_STORE, OUT_STREAM, OUT_AVERAGE = 0, 1, 2      # frun's 6th argument (PAM.h FmodOut)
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


def _parse_block(lines):
    """frun / fdump reply -> (header dict, {column: int array}).

    One parser for every output mode: `frun_stream:` (a stream's first line), `frun:`,
    `frun_writes:` and `frun_ext:` all go into the header dict (the summary's values win);
    the CSV header is `idx,...` (stored or streamed rows) or `pos,...` (average: sums).
    head["streamed"] is True for a stream; head["bad_lines"] counts lines after the CSV header
    that are not a row of the header's width (a transfer error: that row is missing)."""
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
    stats["bad_lines"] += bad
    if header and rows:
        arr = np.array(rows, dtype=np.int64)
        cols = {h: arr[:, i] for i, h in enumerate(header)}
    return head, cols


def frun_command(period_us, slots=2, wdelay_us=0, persist=False, repeats=None, out=None, farred=None):
    """The frun line. Without repeats/out/farred it is the original 4-argument call (and gets
    the original reply); an option left at None is sent as an empty token = its default."""
    args = [period_us, slots, wdelay_us, int(bool(persist))]
    opts = [repeats, out, None if farred is None else int(bool(farred))]
    while opts and opts[-1] is None:
        opts.pop()
    args += ["" if o is None else o for o in opts]
    return "frun," + ",".join(str(a) for a in args) + "\n"


def run_table(ser, period_us, slots=2, wdelay_us=0, persist=False, n=None, abort_after_s=None,
              extra_timeout_s=20, repeats=None, out=None, farred=None, raw_lines=None):
    """Play the uploaded table; returns (header dict, column dict). abort_after_s sends the
    abort ('\\n') after that many seconds: repeated until the reply starts for a stored or
    averaged run, every 0.1 s until the summary arrives for a stream (whose rows are already
    flowing; a byte that lands while the core light-sleeps between rows can be lost). n = table length; with repeats the run is n·repeats samples (repeats 0: open-ended,
    give abort_after_s). raw_lines (a list) receives every line as received."""
    n = n or MAX_SAMPLES
    reps = 1 if repeats is None else repeats
    total = n * reps if reps else int(1e6 * (abort_after_s or 0) / period_us) + 1
    timeout = total * period_us / 1e6 + total * 70 / (BAUD / 10) + extra_timeout_s
    streaming = out == OUT_STREAM
    wake(ser)
    flush_input(ser)
    ser.write(frun_command(period_us, slots, wdelay_us, persist, repeats, out, farred).encode("ascii"))
    t_start = time.monotonic()
    lines, deadline, aborted, last_abort, summary = [], t_start + timeout, False, None, False
    while time.monotonic() < deadline:
        now = time.monotonic()
        if abort_after_s is not None and now - t_start > abort_after_s:
            if streaming:
                if not summary and (last_abort is None or now - last_abort > 0.1):
                    ser.write(b"\n")
                    aborted, last_abort = True, now
            elif not lines:
                ser.write(b"\n")
                aborted = True
        ln = _readline(ser)
        if not ln:
            continue
        lines.append(ln)
        if ln.startswith("frun:"):
            summary = True
        if ln == "frun end":
            break
        if ln.startswith("ERROR"):
            raise AmbitError(ln)
    else:
        raise AmbitError(f"no 'frun end' within {timeout:.0f} s ({len(lines)} lines)")
    if raw_lines is not None:
        raw_lines.extend(lines)
    head, cols = _parse_block(lines)
    head["host_s"] = time.monotonic() - t_start
    head["host_aborted"] = aborted
    # A stored or averaged reply with a row missing or broken in transfer is re-read (the run's
    # data stays on the device until the next frun). A streamed row cannot be: bad_lines shows it.
    head["reread"] = 0
    while not streaming and head["reread"] < 2 and not _complete(head, cols):
        head2, cols2 = fdump(ser)
        stats["rereads"] += 1
        head2.update(host_s=head["host_s"], host_aborted=aborted, reread=head["reread"] + 1)
        head, cols = head2, cols2
    return head, cols


def _complete(head, cols):
    """Every row the summary announces arrived whole (store: got, average: one per position)."""
    if head.get("bad_lines"):
        return False
    rows = head.get("rows", head.get("got", 0))
    first = next(iter(cols.values()), np.empty(0))
    return len(first) == rows


FLOOR_RE = re.compile(r"ERROR frun -20 floor_us=(\d+)")


def query_floor(ser, slots=2, wdelay_us=0, repeats=1, out=OUT_STORE, farred=False):
    """Shortest period the firmware accepts for these options with the uploaded table: asks for
    the minimum period (750 µs) and reads floor_us from the refusal. Returns 750 if accepted
    (the run then plays: use it only with a table that may be played at 750 µs)."""
    wake(ser)
    flush_input(ser)
    ser.write(frun_command(750, slots, wdelay_us, False, repeats, out, farred).encode("ascii"))
    lines = _collect(ser, lambda l: l == "frun end" or l.startswith("ERROR"), 60)
    m = FLOOR_RE.match(lines[-1])
    if m:
        return int(m[1])
    if lines[-1] == "frun end":
        return 750
    raise AmbitError(lines[-1])


def average_means(cols):
    """Average reply (pos, act_mA, count, sum_<col>...) -> {col: per-position mean}."""
    cnt = cols["count"].astype(float)
    return {c[4:]: cols[c] / cnt for c in cols if c.startswith("sum_")}


def fdump(ser):
    wake(ser)
    flush_input(ser)
    ser.write(b"fdump\n")
    lines = _collect(ser, lambda l: l == "frun end", 60)
    return _parse_block(lines)


def calc_signal(dark, lit, num=1):
    dark = np.asarray(dark, dtype=np.float64)
    lit = np.asarray(lit, dtype=np.float64)
    b = np.trunc((lit - dark + 250.0) + 98.0 - dark * 0.006 / num)
    return np.where(lit + 250 < dark, 0.0, np.where(b > 0, b, 0.0))


def actual_ma(levels):
    lv = np.asarray(levels, dtype=int)
    return np.where(lv <= 3, 0, 4 + 2 * ((np.minimum(lv, 255) - 4) // 2))
