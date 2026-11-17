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
        ser.reset_input_buffer()
        ser.write(b"hello\n")
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            m = HELLO_RE.search(ser.readline().decode("ascii", errors="replace"))
            if m:
                return m
    raise AmbitError("no reply to hello")


def _collect(ser, done, timeout):
    lines, deadline = [], time.monotonic() + timeout
    while time.monotonic() < deadline:
        ln = ser.readline().decode("ascii", errors="replace").strip()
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


def _parse_block(lines):
    head, cols, header, rows = {}, {}, None, []
    for ln in lines:
        if ln.startswith("frun:") or ln.startswith("frun_writes:"):
            for tok in ln.split(":", 1)[1].split():
                k, v = tok.split("=", 1)
                head[k] = int(v, 16) if k == "crc" else int(v)
        elif ln.startswith("idx,"):
            header = ln.split(",")
        elif header and ROW_RE.fullmatch(ln):
            vals = ln.split(",")
            if len(vals) == len(header):
                rows.append([int(v) for v in vals])
    if header and rows:
        arr = np.array(rows, dtype=np.int64)
        cols = {h: arr[:, i] for i, h in enumerate(header)}
    return head, cols


def run_table(ser, period_us, slots=2, wdelay_us=0, persist=False, n=None, abort_after_s=None,
              extra_timeout_s=20):
    """Play the uploaded table; returns (header dict, column dict). abort_after_s sends the
    abort ('\\n', repeated) after that many seconds."""
    n = n or MAX_SAMPLES
    timeout = n * period_us / 1e6 + n * 70 / (BAUD / 10) + extra_timeout_s
    wake(ser)
    ser.reset_input_buffer()
    ser.write(f"frun,{period_us},{slots},{wdelay_us},{int(bool(persist))}\n".encode("ascii"))
    t_start = time.monotonic()
    lines, deadline, aborted = [], t_start + timeout, False
    while time.monotonic() < deadline:
        if abort_after_s is not None and not lines and time.monotonic() - t_start > abort_after_s:
            ser.write(b"\n")
            aborted = True
        ln = ser.readline().decode("ascii", errors="replace").strip()
        if not ln:
            continue
        lines.append(ln)
        if ln == "frun end":
            break
        if ln.startswith("ERROR"):
            raise AmbitError(ln)
    else:
        raise AmbitError(f"no 'frun end' within {timeout:.0f} s ({len(lines)} lines)")
    head, cols = _parse_block(lines)
    head["host_s"] = time.monotonic() - t_start
    head["host_aborted"] = aborted
    return head, cols


def fdump(ser):
    wake(ser)
    ser.reset_input_buffer()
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
