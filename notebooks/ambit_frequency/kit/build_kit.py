"""Assemble the AMBIT kit: a folder a collaborator unzips and double-clicks to measure in the browser.

    python notebooks/ambit_frequency/kit/build_kit.py [--out DIR] [--no-zip] [--allow-dirty]

Output (default <repo>/dist/, git-ignored): AMBIT_fluo_kit_<version>/ and the same as .zip.

    START.bat              kit/uv.exe runs kit/kit.py in the locked environment: set-up, then
                           the notebook in Jupyter in the browser
    README.txt             the collaborator's instructions
    fluo_freq_response.ipynb, helper_ambit_frequency.py
                           the notebook (outputs cleared, kernel "AMBIT kit", SAVE_DIR a new
                           results/<date_time>/ per Run All) and its helper
    .vscode/extensions.json  VS Code, the alternative to the browser, recommends the Python and
                           Jupyter extensions
    firmware/              bootloader.bin, partitions.bin, boot_app0.bin, ambit-fw-v<version>.bin
                           and manifest.json: the layout and manifest of a release (.github/workflows/pr.yml)
    kit/                   uv.exe, kit.py, pyproject.toml, uv.lock, .python-version, build.json
    results/               the notebook's data, one folder per Run All; logs/ (kit.py)

The firmware is built here, from the checked-out commit, with AMBIT_RELEASE_VERSION set to its
`git describe` (no "-dirty": the kit decides whether to flash by comparing that string with the
AMBIT's `hello`, so it must name the source exactly). A firmware source with uncommitted changes
is refused unless --allow-dirty, which then keeps the "-dirty" suffix. Windows only (uv.exe is
the x86-64 Windows build, which also runs on Windows on ARM).
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import urllib.request
import zipfile
from datetime import datetime, timezone
from pathlib import Path

SRC = Path(__file__).resolve().parent
NB_SRC = SRC.parent
REPO = SRC.parents[2]
NOTEBOOK = "fluo_freq_response.ipynb"
HELPER = "helper_ambit_frequency.py"
# The uv release this kit was tested with; its zip is checked against the release's .sha256.
UV_VERSION = "0.11.11"
UV_ASSET = "uv-x86_64-pc-windows-msvc.zip"
FIRMWARE_INPUTS = ["src", "lib", "include", "platformio.ini", "tools"]
KIT_FILES = ["kit.py", "pyproject.toml", "uv.lock", ".python-version"]
# The notebook keeps its runs in memory unless SAVE_DIR is set. The kit's copy saves each Run All
# (cell 1 runs again) to a new results/<date_time>/, relative to the notebook's folder, where
# VS Code and Jupyter start its kernel; the plots stay in the notebook.
SAVE_DIR_LINE = ('SAVE_DIR = Path("results", time.strftime("%Y-%m-%d_%H%M"))  '
                 '# kit: each Run All saves its CSV + JSON in a new folder')
# kit.py registers this kernel (KERNEL, KERNEL_LABEL there); naming it here lets an editor pick it.
KERNELSPEC = {"display_name": "AMBIT kit", "language": "python", "name": "ambit-kit"}
# What VS Code needs to run a notebook in a Python kernel; it offers to install them.
VSCODE_RECOMMENDATIONS = {"recommendations": ["ms-python.python", "ms-toolsai.jupyter"]}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=REPO, text=True).strip()


def version(allow_dirty):
    dirty = git("status", "--porcelain", "--", *FIRMWARE_INPUTS)
    if dirty and not allow_dirty:
        sys.exit(f"firmware sources have uncommitted changes (use --allow-dirty to build anyway):\n{dirty}")
    return git("describe", "--tags", "--always").lstrip("vV") + ("-dirty" if dirty else "")


def build_firmware(ver):
    pio = shutil.which("pio") or str(Path.home() / ".platformio" / "penv" / "Scripts" / "pio.exe")
    # A build dir of its own, so the kit build never mixes objects with the dev or diag builds.
    build_dir = Path(os.environ["LOCALAPPDATA"]) / "pio_build" / "ambit_kit"
    env = dict(os.environ, AMBIT_RELEASE_VERSION=ver, PLATFORMIO_BUILD_DIR=str(build_dir))
    subprocess.run([pio, "run", "-e", "ambit"], cwd=REPO, env=env, check=True)
    out = build_dir / "ambit"
    app = (out / "firmware.bin").read_bytes()
    # As pr.yml checks: the injected version is embedded verbatim, since hello reports it.
    if b"\0" + ver.encode() + b"\0" not in app:
        sys.exit(f"firmware.bin does not carry the version string {ver!r}")
    boot_app0 = Path.home() / ".platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin"
    return {"bootloader.bin": out / "bootloader.bin", "partitions.bin": out / "partitions.bin",
            "boot_app0.bin": boot_app0, f"ambit-fw-v{ver}.bin": out / "firmware.bin"}


def write_firmware(dest, ver, images):
    dest.mkdir()
    for name, src in images.items():
        shutil.copyfile(src, dest / name)
    app_name = f"ambit-fw-v{ver}.bin"

    def entry(file, offset):
        data = (dest / file).read_bytes()
        return {"file": file, "offset": offset, "size": len(data), "sha256": hashlib.sha256(data).hexdigest()}

    # Same fields as the release manifest (pr.yml), so the Calibratron could flash this folder too.
    manifest = {
        "name": "ambit-iot",
        "version": ver,
        "chip": "esp32c3",
        "flash": [entry("bootloader.bin", "0x0"), entry("partitions.bin", "0x8000"),
                  entry("boot_app0.bin", "0xe000"), entry(app_name, "0x10000")],
        "ota": {"file": app_name},
    }
    (dest / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")


def write_notebook(dest):
    nb = json.loads((NB_SRC / NOTEBOOK).read_text(encoding="utf-8"))
    nb["metadata"]["kernelspec"] = KERNELSPEC
    hits = {"save": 0, "import": 0}
    for cell in nb["cells"]:
        if cell["cell_type"] != "code":
            continue
        # Outputs cleared: plots of our own run would read as the collaborator's if a cell failed.
        cell["outputs"], cell["execution_count"] = [], None
        src = cell["source"]
        for i, line in enumerate(src):
            if line.startswith("SAVE_DIR = None"):
                src[i] = SAVE_DIR_LINE + ("\n" if line.endswith("\n") else "")
                hits["save"] += 1
        if any(line.startswith("SAVE_DIR = Path(") for line in src):
            i = src.index("from pathlib import Path\n")       # ValueError if the cell changed
            src.insert(i + 1, "import time\n")
            hits["import"] += 1
    if hits != {"save": 1, "import": 1}:
        sys.exit(f"expected one 'SAVE_DIR = None' line in {NOTEBOOK}, in the cell that imports Path: {hits}")
    (dest / NOTEBOOK).write_text(json.dumps(nb, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    shutil.copyfile(NB_SRC / HELPER, dest / HELPER)


def fetch_uv(dest):
    cache = Path(os.environ["LOCALAPPDATA"]) / "ambit_kit_build"
    cache.mkdir(parents=True, exist_ok=True)
    url = f"https://github.com/astral-sh/uv/releases/download/{UV_VERSION}/{UV_ASSET}"
    zpath = cache / f"{UV_VERSION}-{UV_ASSET}"
    with urllib.request.urlopen(url + ".sha256") as r:
        want = r.read().decode().split()[0].lower()
    if not zpath.exists() or hashlib.sha256(zpath.read_bytes()).hexdigest() != want:
        with urllib.request.urlopen(url) as r:
            data = r.read()
        if hashlib.sha256(data).hexdigest() != want:
            sys.exit(f"{UV_ASSET} {UV_VERSION}: sha256 does not match the release's")
        zpath.write_bytes(data)
    with zipfile.ZipFile(zpath) as z:
        (dest / "uv.exe").write_bytes(z.read("uv.exe"))


def crlf(src, dest):
    """Batch files and Notepad want CRLF whatever git checked out."""
    text = src.read_text(encoding="utf-8").replace("\r\n", "\n")
    dest.write_bytes(text.replace("\n", "\r\n").encode("utf-8"))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=REPO / "dist")
    ap.add_argument("--no-zip", action="store_true")
    ap.add_argument("--allow-dirty", action="store_true")
    args = ap.parse_args()

    ver = version(args.allow_dirty)
    name = f"AMBIT_fluo_kit_{ver}"
    root = args.out / name
    if root.exists():
        if not (root / "kit" / "build.json").exists():
            sys.exit(f"{root} exists and is not a kit: not touching it")
        shutil.rmtree(root)
    images = build_firmware(ver)
    root.mkdir(parents=True)
    write_firmware(root / "firmware", ver, images)
    write_notebook(root)
    (root / ".vscode").mkdir()
    (root / ".vscode" / "extensions.json").write_text(json.dumps(VSCODE_RECOMMENDATIONS, indent=2),
                                                      encoding="utf-8")
    (root / "kit").mkdir()
    for f in KIT_FILES:
        shutil.copyfile(SRC / f, root / "kit" / f)
    fetch_uv(root / "kit")
    (root / "kit" / "build.json").write_text(json.dumps({
        "firmware": ver, "commit": git("rev-parse", "HEAD"), "uv": UV_VERSION,
        "built": datetime.now(timezone.utc).isoformat(timespec="seconds")}), encoding="utf-8")
    crlf(SRC / "START.bat", root / "START.bat")
    crlf(SRC / "README.txt", root / "README.txt")
    (root / "results").mkdir()
    print(f"kit: {root}")
    if not args.no_zip:
        zpath = shutil.make_archive(str(root), "zip", root_dir=args.out, base_dir=name)
        print(f"zip: {zpath} ({Path(zpath).stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
