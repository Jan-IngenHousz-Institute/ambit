"""AMBIT kit: the Python environment, the "AMBIT kit" kernel, the AMBIT's firmware, then the notebook.

START.bat runs this through the kit's own uv (kit/uv.exe), which provides the pinned Python and
packages (kit/pyproject.toml + uv.lock) under %LOCALAPPDATA%\\AMBIT_kit: never inside the kit
folder, which is often in OneDrive, and OneDrive sync fights a Python environment (the same
reason platformio.ini builds under LOCALAPPDATA).

  1. Kernel: register a Jupyter kernel "AMBIT kit" (name ambit-kit) that runs this environment's
     Python, inside the environment (the browser's Jupyter, which ignores the user's Jupyter
     folders) and for the user (VS Code, JupyterLab, PyCharm look there). The kit's notebook
     names that kernel, so Jupyter or an editor picks it by itself; a unique name, because a
     Jupyter or Anaconda already on the computer often owns "python3". The kernel's own env
     keeps that other Python's settings out: inline plots even if MPLBACKEND is set, IPython
     and matplotlib folders of its own, no __pycache__ next to the notebook.
  2. Firmware: find the AMBIT (every USB serial port is asked `hello`, opened without DTR/RTS so
     nothing resets) and compare its firmware with firmware/manifest.json. Different or unknown:
     write the four images of the release layout with esptool, as `pio run -t upload` does,
     without erasing, so NVS (calibration, name) stays. Before writing, the partition table on
     the device must list the same partitions as the kit's: a different layout could put NVS
     elsewhere and the calibration would be lost, so the kit stops instead (platformio.ini asks
     the same check before reflashing a fielded unit). No AMBIT connected: the collaborator
     connects it and looks again, or goes on without the check.
  3. VS Code, the alternative to the browser: .vscode/settings.json points the kit folder at this
     Python; the kit's .vscode/extensions.json makes VS Code offer the extensions a notebook needs.
  4. Browser: Jupyter Notebook opens fluo_freq_response.ipynb. The START window is its server:
     closing the window stops the notebook.

Each start appends to results/logs/start_<date_time>.log (Jupyter's own output goes to
jupyter_<date_time>.log); the notebook saves each Run All's data to results/<date_time>/.

Options (for whoever supports the collaborator): --port COMx skips the search.
"""
import argparse
import hashlib
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import time
import traceback
from datetime import datetime
from pathlib import Path

KIT = Path(__file__).resolve().parent
ROOT = KIT.parent
FW_DIR = ROOT / "firmware"
RESULTS = ROOT / "results"
LOGS = RESULTS / "logs"
NOTEBOOK = "fluo_freq_response.ipynb"
HOME = Path(os.environ.get("AMBIT_KIT_HOME") or Path(os.environ.get("LOCALAPPDATA", Path.home())) / "AMBIT_kit")
KERNEL, KERNEL_LABEL = "ambit-kit", "AMBIT kit"     # build_kit.py writes the same into the notebook

# The probe reuses the notebook's own serial code, so the kit and the notebook find the AMBIT the
# same way. Agg first: the helper imports pyplot, and this console process draws nothing.
import matplotlib  # noqa: E402

matplotlib.use("Agg")
sys.dont_write_bytecode = True      # no __pycache__ next to the notebook, in the folder they send back
sys.path.insert(0, str(ROOT))
import serial  # noqa: E402
import serial.tools.list_ports  # noqa: E402
from helper_ambit_frequency import KNOWN_VIDS, AmbitError, open_port, wake  # noqa: E402

# How `pio run -t upload` writes this board (platform-espressif32 builder/main.py): the
# esp32-c3-devkitm-1 board says qio at 80 MHz, which Arduino builds flash as dio; 4 MB;
# compressed; 460800 baud. Same esptool release as PlatformIO's tool-esptoolpy (pyproject.toml).
ESPTOOL_BAUD = "460800"
FLASH_ARGS = ["-z", "--flash_mode", "dio", "--flash_freq", "80m", "--flash_size", "4MB"]
WAIT_FOR_PORT_S = 15                # for a USB port to appear before asking the collaborator


class KitError(RuntimeError):
    """A problem the collaborator can act on: the message says what to do."""


class Log:
    """Print to the console and append to results/logs/start_<date_time>.log."""

    def __init__(self, path):
        self.path = path
        self.f = open(path, "a", encoding="utf-8")

    def __call__(self, msg=""):
        print(msg, flush=True)
        self.quiet(msg)

    def quiet(self, msg):
        self.f.write(f"{datetime.now():%H:%M:%S}  {msg}\n")
        self.f.flush()


def ask(prompt):
    """The answer, lowercase; None without a console to answer from (then every question skips)."""
    try:
        return input(prompt).strip().lower()
    except EOFError:
        return None


# ── kernel ────────────────────────────────────────────────────────────────────────────────
def kernel_env():
    return {"MPLBACKEND": "module://matplotlib_inline.backend_inline",
            "PYTHONDONTWRITEBYTECODE": "1",
            "IPYTHONDIR": str(HOME / "ipython"),
            "MPLCONFIGDIR": str(HOME / "matplotlib")}


def register_kernel(log):
    """Written at every start: the environment's path is in it, and LOCALAPPDATA can move."""
    from ipykernel.kernelspec import install
    for where in ({"user": True}, {"prefix": sys.prefix}):
        path = install(kernel_name=KERNEL, display_name=KERNEL_LABEL, env=kernel_env(), **where)
        log.quiet(f"kernel {KERNEL} -> {path}")


# ── finding the AMBIT ─────────────────────────────────────────────────────────────────────
def usb_ports():
    """USB serial ports, the known AMBIT bridges first. Ports without a USB id (Bluetooth, a
    motherboard COM1) are never an AMBIT and some answer slowly, so they are skipped."""
    ports = [p for p in serial.tools.list_ports.comports() if p.vid is not None]
    return sorted(ports, key=lambda p: (p.vid not in KNOWN_VIDS, p.device))


def probe(device):
    """("ok", hello match) | ("busy", error) | ("error", error) | ("silent", None)."""
    try:
        ser = open_port(device)
    except serial.SerialException as e:
        text = str(e)
        busy = "denied" in text.lower() or "permission" in text.lower() or "in use" in text.lower()
        return ("busy" if busy else "error"), text
    try:
        time.sleep(0.3)
        return "ok", wake(ser)
    except AmbitError:
        return "silent", None
    finally:
        ser.close()


def describe(p):
    return f"{p.device} ({p.description})"


def find_ambit(log, port=None, wait_s=WAIT_FOR_PORT_S):
    """(port, hello match); (port, None) for an AMBIT that does not answer and that the
    collaborator chose to install the firmware on; (None, why) to go on without the firmware step."""
    if port:
        state, info = probe(port)
        if state == "ok":
            return port, info
        if state == "busy":
            raise KitError(f"{port} is in use by another program. Close it and start again.")
        return port, None
    deadline, told = time.monotonic() + wait_s, False
    while True:
        ports = usb_ports()
        if not ports:
            if time.monotonic() < deadline:
                if not told:
                    log("Looking for the AMBIT: connect it with its USB cable now if it is not connected ...")
                    told = True
                time.sleep(1)
                continue
            log("No AMBIT found: nothing is connected to a USB port that could be one.")
            if ask("Connect the AMBIT, then press Enter to look again (type s and press Enter to go on "
                   "without it): ") in ("s", None):
                return None, "no AMBIT connected"
            deadline = time.monotonic() + 5     # the port of an AMBIT plugged in just now
            continue
        seen = []
        for _ in range(2):              # a second pass: an AMBIT plugged in just now may still be booting
            seen = []
            for p in ports:
                state, info = probe(p.device)
                log.quiet(f"probe {describe(p)}: {state} {info.group(0) if state == 'ok' else info or ''}")
                if state == "ok":
                    return p.device, info
                seen.append((p, state))
            time.sleep(2)
        busy = [p for p, s in seen if s == "busy"]
        if busy:
            log(f"{', '.join(p.device for p in busy)} is in use by another program: another START window "
                f"(close it), a notebook in VS Code (restart its kernel), a serial monitor, the Calibratron app.")
            if ask("Close it, then press Enter to look again (type s and press Enter to skip this "
                   "check): ") in ("s", None):
                return None, "skipped"
            continue
        log("No AMBIT answered on " + ", ".join(describe(p) for p, _ in seen) + ".")
        log("If the AMBIT is connected, its firmware may be missing or damaged; the kit can install it.")
        if len(seen) == 1:
            dev = seen[0][0].device
            if ask(f"Install the AMBIT firmware on {dev}? Type y and press Enter (only Enter: skip): ") == "y":
                return dev, None
        else:
            for i, (p, _) in enumerate(seen, 1):
                log(f"  {i}. {describe(p)}")
            pick = ask("Type the number of the AMBIT's port to install the firmware on it (only Enter: skip): ") or ""
            if pick.isdigit() and 1 <= int(pick) <= len(seen):
                return seen[int(pick) - 1][0].device, None
        return None, "skipped"


# ── firmware ──────────────────────────────────────────────────────────────────────────────
def esptool(port, chip, args, log):
    """Run esptool; its output goes to the console and the log (progress lines console only)."""
    cmd = [sys.executable, "-m", "esptool", "--chip", chip, "--port", port, "--baud", ESPTOOL_BAUD, *args]
    log.quiet("$ esptool " + " ".join(cmd[3:]))
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            encoding="utf-8", errors="replace", bufsize=1)
    progress = False
    for line in proc.stdout:
        line = line.rstrip()
        if line.startswith("Writing at") or line.startswith("Reading at") or line.endswith("%)"):
            print("\r  " + line, end="", flush=True)
            progress = True
            continue
        if progress:
            print()
            progress = False
        if line:
            log("  " + line)
    if progress:
        print()
    return proc.wait()


def partition_entries(blob):
    """(name, type, subtype, offset, size) of each entry of an ESP32 partition table binary."""
    out = []
    for i in range(0, len(blob) - 31, 32):
        e = blob[i:i + 32]
        if e[:2] != b"\xaa\x50":
            break
        out.append((e[12:28].split(b"\0")[0].decode("ascii", "replace"), e[2], e[3],
                    int.from_bytes(e[4:8], "little"), int.from_bytes(e[8:12], "little")))
    return out


def check_files(man):
    for e in man["flash"]:
        data = (FW_DIR / e["file"]).read_bytes()
        if len(data) != e["size"] or hashlib.sha256(data).hexdigest() != e["sha256"]:
            raise KitError(f"firmware/{e['file']} is damaged (its checksum does not match). "
                           f"Copy the kit again from the original.")


def connect_failed():
    return KitError("Could not put the AMBIT into update mode. Check that it is connected with the "
                    "kit's USB cable (the debug cable that can update firmware), that no other program "
                    "uses it, then start again.")


def flash(port, man, log):
    check_files(man)
    chip = man["chip"]
    HOME.mkdir(parents=True, exist_ok=True)
    table = HOME / "device_partitions.bin"
    table.unlink(missing_ok=True)
    log("Checking the AMBIT's flash layout ...")
    kit_table = next(e for e in man["flash"] if e["offset"] == "0x8000")
    rc = esptool(port, chip, ["--before", "default_reset", "--after", "hard_reset",
                              "read_flash", "0x8000", hex(kit_table["size"]), str(table)], log)
    if rc != 0 or not table.exists():
        raise connect_failed()
    have = partition_entries(table.read_bytes())
    want = partition_entries((FW_DIR / kit_table["file"]).read_bytes())
    log.quiet(f"device partitions {have}")
    if have and have != want:
        log.quiet(f"kit partitions    {want}")
        raise KitError("This AMBIT's flash layout differs from the kit's, so updating it could lose its "
                       "calibration. Nothing was written.")
    if not have:
        log("  (no partition table on the AMBIT yet: a blank or damaged flash)")
    log("Writing the firmware (about 30 s). Do not unplug the AMBIT ...")
    args = ["--before", "default_reset", "--after", "hard_reset", "write_flash", *FLASH_ARGS]
    for e in man["flash"]:
        args += [e["offset"], str(FW_DIR / e["file"])]
    if esptool(port, chip, args, log) != 0:
        raise KitError("Writing the firmware failed. Check the cable and start again: the kit will "
                       "find the AMBIT and write it again.")


def after_flash(port, want, log):
    time.sleep(1.5)                     # boot banner and NVS dump
    for _ in range(10):
        state, info = probe(port)
        if state == "ok":
            log(f"AMBIT '{info['name']}' restarted with firmware {info['fw']}.")
            if info["fw"] != want:
                raise KitError(f"The AMBIT reports firmware {info['fw']} after the update, not {want}.")
            return info
        time.sleep(1)
    raise KitError("The AMBIT did not answer after the update. Unplug it, plug it in again and start again.")


def firmware(log, man, port=None):
    """Bring a connected AMBIT to the kit's firmware; returns the summary line."""
    want = man["version"]
    port, hello = find_ambit(log, port)
    if port is None:
        return (f"not checked ({hello}). Before measuring, close this window and start again with "
                f"the AMBIT connected.")
    if hello is None:
        flash(port, man, log)
        hello = after_flash(port, want, log)
        return f"'{hello['name']}' on {port}: firmware {want} installed now"
    have = hello["fw"]
    log(f"Found AMBIT '{hello['name']}' on {port}, firmware {have or 'unknown (it reports no version)'}.")
    if have == want:
        return f"'{hello['name']}' on {port}: firmware {want}, up to date"
    log(f"This kit needs firmware {want}: updating the AMBIT now.")
    flash(port, man, log)
    hello = after_flash(port, want, log)
    return f"'{hello['name']}' on {port}: firmware updated to {want}"


# ── VS Code ───────────────────────────────────────────────────────────────────────────────
def vscode_settings():
    """When the kit folder is opened in VS Code: its interpreter is this Python, and a notebook
    runs in its own folder (the default; a user setting could say the workspace root), where the
    helper and results/ are. The Python and Jupyter extensions VS Code offers by itself, from the
    kit's .vscode/extensions.json and on opening a notebook."""
    path = ROOT / ".vscode" / "settings.json"
    path.parent.mkdir(exist_ok=True)
    try:
        settings = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        settings = {}
    settings.update({"python.defaultInterpreterPath": sys.executable,
                     "jupyter.notebookFileRoot": "${fileDirname}"})
    path.write_text(json.dumps(settings, indent=2), encoding="utf-8")


# ── browser ───────────────────────────────────────────────────────────────────────────────
def jupyter_env():
    """Jupyter and IPython settings of their own under AMBIT_KIT_HOME, so a Jupyter or
    Anaconda already on the computer (its config, its kernels) plays no part."""
    env = os.environ.copy()
    env.pop("JUPYTER_PATH", None)       # searched before everything else
    env.update(JUPYTER_CONFIG_DIR=str(HOME / "jupyter" / "config"),
               JUPYTER_DATA_DIR=str(HOME / "jupyter" / "data"),
               JUPYTER_PREFER_ENV_PATH="1")
    return env


def open_in_browser(log, stamp):
    log("The notebook opens in your browser in a few seconds. Then:")
    log("  1. Click  Run > Run All Cells.")
    log("  2. Wait until every cell has run (about a minute): a cell still running shows [*].")
    log("  3. Click  File > Save Notebook.")
    log("  4. Close the browser tab and this window. Send back the results folder and fluo_freq_response.ipynb.")
    log("Keep this window open while you work: closing it stops the notebook.")
    log()
    # Jupyter's own console output (and the kernel's, e.g. its TCP-without-encryption warning,
    # which only concerns a network-reachable kernel: this one listens on localhost) would bury
    # the steps above, so it goes to a log; the console gets the notebook's address only, for
    # when the browser does not open by itself.
    cmd = [sys.executable, "-m", "notebook", f"--ServerApp.root_dir={ROOT}", str(ROOT / NOTEBOOK)]
    log.quiet("$ " + " ".join(cmd[1:]))
    with open(LOGS / f"jupyter_{stamp}.log", "a", encoding="utf-8") as jlog:
        proc = subprocess.Popen(cmd, cwd=ROOT, env=jupyter_env(), stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
        try:
            shown = False
            for line in proc.stdout:
                jlog.write(line)
                jlog.flush()
                m = re.search(r"(http://(?:localhost|127\.0\.0\.1):\d+)/\S*token=(\w+)", line)
                if m and not shown:
                    log(f"If the browser did not open, paste this address in it:\n"
                        f"  {m[1]}/tree/{NOTEBOOK}?token={m[2]}")
                    shown = True
            return proc.wait()
        except KeyboardInterrupt:
            proc.terminate()
            return 0


# ── main ──────────────────────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", help="the AMBIT's serial port, e.g. COM5 (default: search)")
    args = ap.parse_args()

    LOGS.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
    log = Log(LOGS / f"start_{stamp}.log")
    try:
        man = json.loads((FW_DIR / "manifest.json").read_text(encoding="utf-8"))
        build = KIT / "build.json"
        log.quiet(f"kit {build.read_text(encoding='utf-8').strip() if build.exists() else '?'}")
        log.quiet(f"{platform.platform()}, Python {platform.python_version()} at {sys.executable}, kit at {ROOT}")
        log(f"AMBIT kit, firmware {man['version']}")
        log()
        register_kernel(log)
        fw = firmware(log, man, args.port)
        vscode_settings()
        log()
        log("Set up.")
        log(f"  Python   the notebook runs in the kernel \"{KERNEL_LABEL}\"")
        log(f"  AMBIT    {fw}")
        log()
        return open_in_browser(log, stamp)
    except KeyboardInterrupt:
        log("Stopped.")
        return 1
    except Exception as e:
        if isinstance(e, KitError):
            log()
            log(str(e))
        else:
            log.quiet(traceback.format_exc())
            traceback.print_exc()
            log()
            log("Unexpected error.")
        log(f"The log is results\\logs\\{log.path.name}: send it to the person who gave you this kit.")
        return 1


if __name__ == "__main__":
    sys.exit(main())
