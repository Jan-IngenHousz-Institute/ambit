AMBIT kit: fluorescence frequency response
==========================================

You need this folder, the AMBIT with its USB cable, and a Windows 10 or 11 computer
with a web browser. The first start needs internet (it downloads Python and its
packages, about 150 MB); later starts work offline.


Measure
-------

1. If you received a .zip file: right-click it, choose "Extract All", and open the
   extracted folder. Do not start the kit from inside the .zip file.

2. Connect the AMBIT to the computer with the USB cable.

3. Double-click START.bat.
   - If Windows asks whether to run it, click "Run". If it says "Windows protected
     your PC", click "More info", then "Run anyway".
   - A black window opens. The first time it takes a few minutes. It prepares Python,
     checks the AMBIT and updates its firmware if needed (about 30 seconds; do not
     unplug the AMBIT then).
   - Then the notebook opens in your web browser. Keep the black window open while
     you work: closing it stops the notebook.

4. In the browser, click Run > Run All Cells. It takes about a minute. A cell that
   is still running shows [*] on its left; wait until none does.

5. Click File > Save Notebook.

6. Close the browser tab and the black window.

7. Send back the "results" folder and the file fluo_freq_response.ipynb: select both,
   right-click, choose "Send to > Compressed (zipped) folder", and send that zip.

Each Run All saves its measured data in a new folder inside "results", named after
the date and time. The plots are in the notebook, and the next Run All replaces them,
so send the notebook back after each session.


With VS Code instead (optional)
-------------------------------

If you prefer Visual Studio Code to the browser:

- Do steps 1 to 3 once, then close the browser tab and the black window. Do them
  again with a new kit, another AMBIT, or after a firmware message.
- In VS Code click File > Open Folder..., choose this folder, and click "Select
  Folder". If VS Code asks whether you trust the authors of the files, click "Yes,
  I trust the authors". If it offers to install the Python and Jupyter extensions,
  click "Install".
- Open fluo_freq_response.ipynb. At its top right it should say "AMBIT kit". If it
  says "Select Kernel" instead: click it, then "Jupyter Kernel...", then "AMBIT kit".
- Click "Run All", wait until every cell shows a green tick, then File > Save, and
  send back as in step 7.


If something goes wrong
-----------------------

- The black window says "No AMBIT found": check the cable, try another USB socket,
  then press Enter in the black window to look again.
- It says a port is "in use by another program": another black window of the kit
  is still open, or VS Code still has the notebook connected. Close it (in VS Code
  click "Restart" at the top of the notebook), then press Enter in the black window.
- The browser does not open: the black window shows an address starting with
  http://localhost. Copy it into the browser's address bar.
- Windows blocks START.bat completely: right-click the .zip file (before extracting),
  choose Properties, tick "Unblock", click OK, then extract it again.
- Anything else: send the folder results\logs to the person who gave you this kit.

To remove everything the kit installed on the computer, delete this folder and the
folders %LOCALAPPDATA%\AMBIT_kit and %APPDATA%\jupyter\kernels\ambit-kit (paste each
name in the File Explorer address bar).
