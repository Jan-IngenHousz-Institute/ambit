@echo off
rem AMBIT kit: double-click it. See README.txt. It prepares Python and the "AMBIT kit"
rem kernel, checks the AMBIT's firmware (kit\kit.py), then opens the notebook in Jupyter in
rem the browser. This window is the notebook's server: closing it stops the notebook.
rem
rem Everything the kit installs (Python, packages, Jupyter settings) goes to
rem %LOCALAPPDATA%\AMBIT_kit: outside this folder, which may sit in OneDrive, whose sync
rem fights a Python environment. uv.exe (kit\) fetches the pinned Python and the locked
rem packages on the first start (internet, about 150 MB) and reuses them afterwards.
rem No admin rights, PATH change or installer. The kernel is also registered for the user
rem (%APPDATA%\jupyter\kernels\ambit-kit); delete both folders to remove it all.
setlocal
cd /d "%~dp0"
title AMBIT kit
if not exist "kit\uv.exe" goto :unzipped

set "AMBIT_KIT_HOME=%LOCALAPPDATA%\AMBIT_kit"
set "UV_PROJECT_ENVIRONMENT=%AMBIT_KIT_HOME%\venv"
set "UV_PYTHON_INSTALL_DIR=%AMBIT_KIT_HOME%\python"
set "UV_CACHE_DIR=%AMBIT_KIT_HOME%\cache"
rem Only uv's own Python: another Python on the computer must not change the results.
set "UV_PYTHON_PREFERENCE=only-managed"
set "UV_NO_CONFIG=1"
rem Trust the Windows certificate store: institutes often inspect HTTPS with their own
rem certificate, which uv's built-in list would reject.
set "UV_SYSTEM_CERTS=1"
set "PYTHONUTF8=1"
set "PYTHONPATH="
set "PYTHONHOME="
set "VIRTUAL_ENV="
set "CONDA_PREFIX="

echo Setting up the AMBIT kit, then the notebook opens in your browser. The first time it
echo downloads about 150 MB and takes a few minutes; later it takes seconds.
echo.
"kit\uv.exe" run --frozen --project kit python kit\kit.py %*
if errorlevel 1 goto :failed
echo.
echo Press any key to close this window.
pause >nul
exit /b 0

:failed
echo.
echo The kit stopped: read the message above. Press any key to close this window.
pause >nul
exit /b 1

:unzipped
echo This folder is incomplete, or it is still inside the .zip file.
echo Unzip it first: right-click the .zip file, choose Extract All, then double-click
echo START.bat in the unzipped folder.
pause
exit /b 1
