"""Soak every waveform of fluo_freq_response.ipynb on the AMBIT (FREQ_RESPONSE_BENCH.md §1c): REPEAT = 0
in every section and each run cell interrupted through the kernel (the ■ path) after SOAK_S seconds;
analysis cells as written. Extra chirp sections (linear sine, quadratic square) so every chirp variant
gets its own soak. Writes the executed notebook and its figures (<out>_c<cell>_<k>.png) and prints
every cell's duration and text output.

    python fmod_notebook_soak.py <out.ipynb> [soak_s=305] [port=COM3]
"""
import base64
import os
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import nbformat
from nbclient import NotebookClient

NB_DIR = str(Path(__file__).resolve().parents[2] / "notebooks" / "ambit_frequency")
out_path = sys.argv[1]
SOAK_S = int(sys.argv[2]) if len(sys.argv) > 2 else 305
PORT = sys.argv[3] if len(sys.argv) > 3 else "COM3"

nb = nbformat.read(os.path.join(NB_DIR, "fluo_freq_response.ipynb"), as_version=4)
cells = nb.cells
for c in cells:
    if c.cell_type != "code":
        continue
    if "PORT = None " in c.source:
        c.source = c.source.replace("PORT = None ", f'PORT = "{PORT}"', 1)
    c.source = re.sub(r"^REPEAT(\s*)= \d+", r"REPEAT\1= 0", c.source, flags=re.M)

# extra chirp variants after the chirp section
i_ch = next(i for i, c in enumerate(cells) if c.cell_type == "code" and "chirp_plan = plan_chirp(" in c.source)
extra = []
for kind, shape, f_end in (("linear", "sine", 50), ("quadratic", "square", 20)):
    tag = f"chirp_{kind}_{shape}"
    s = cells[i_ch].source
    s = s.replace('KIND         = "log"', f'KIND         = "{kind}"').replace('SHAPE        = "sine"', f'SHAPE        = "{shape}"')
    s = s.replace("F_START, F_END = 0.5, 50", f"F_START, F_END = 0.5, {f_end}").replace("chirp_plan", f"{tag}_plan")
    extra += [nbformat.v4.new_markdown_cell(f"### soak: {kind} {shape} chirp"), nbformat.v4.new_code_cell(s),
              nbformat.v4.new_code_cell(f"{tag} = amb.run({tag}_plan)"), nbformat.v4.new_code_cell(f"{tag}_res = analyse({tag})")]
i_after = i_ch + 3
cells[i_after:i_after] = extra
if not any(c.cell_type == "code" and "amb.close()" in c.source for c in cells):
    nb.cells.append(nbformat.v4.new_code_cell("amb.close()"))


def timeout_for(cell):
    return SOAK_S if "amb.run(" in cell.source else 900


client = NotebookClient(nb, timeout=900, timeout_func=timeout_for, kernel_name="python3", interrupt_on_timeout=True,
                        resources={"metadata": {"path": NB_DIR}})
t0 = time.monotonic()
try:
    client.execute()
finally:
    print(f"elapsed {time.monotonic() - t0:.0f} s")
    nbformat.write(nb, out_path)

for i, c in enumerate(nb.cells):
    if c.cell_type != "code":
        continue
    ex = c.metadata.get("execution", {})
    dt = ""
    if "iopub.execute_input" in ex and "shell.execute_reply" in ex:
        f = lambda s: datetime.fromisoformat(s.replace("Z", "+00:00"))
        dt = f" ({(f(ex['shell.execute_reply']) - f(ex['iopub.execute_input'])).total_seconds():.0f} s)"
    first = c.source.splitlines()[0][:70] if c.source else ""
    print(f"\n=== cell {i}{dt}: {first}")
    k = 0
    for o in c.get("outputs", []):
        if o.get("output_type") == "stream":
            print(f"[{o['name']}]", o["text"].rstrip()[-2500:])
        elif o.get("output_type") == "error":
            print("[ERROR]", o["ename"], o["evalue"])
        elif "image/png" in o.get("data", {}):
            png = out_path.replace(".ipynb", f"_c{i}_{k}.png")
            open(png, "wb").write(base64.b64decode(o["data"]["image/png"]))
            print(f"[image] {png}")
            k += 1
