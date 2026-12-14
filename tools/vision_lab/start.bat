@echo off
REM ============================================================
REM  Vision Lab launcher
REM  Keep this file PURE ASCII and CRLF.
REM  cmd.exe parses .bat with the OEM codepage (936/GBK on CN
REM  Windows), so a UTF-8 file with Chinese text gets mis-decoded
REM  and even ASCII keywords like "if" can be split.
REM
REM  Flow: find python -> build DLL from vision\vision.c -> run UI
REM  The DLL is rebuilt on EVERY start so the UI always matches
REM  the sources in vision\ (that folder is the single source of
REM  truth for the algorithm).
REM ============================================================

cd /d "%~dp0"

REM tkinter is required. Some bundled pythons lack it, Anaconda has it.
REM Straight-line checks: easier to read and to debug than goto chains.

set "PY="

if defined PY goto run
python -c "import tkinter" >nul 2>nul
if not errorlevel 1 set "PY=python"

if defined PY goto run
if not exist "%USERPROFILE%\anaconda3\python.exe" goto no_tk
"%USERPROFILE%\anaconda3\python.exe" -c "import tkinter" >nul 2>nul
if errorlevel 1 goto no_tk
set PY=%USERPROFILE%\anaconda3\python.exe

:run
REM ---- build the DLL from vision\vision.c ----
echo Building vision module ...
"%PY%" build_clib.py
if errorlevel 1 goto build_fail

REM ---- run the UI ----
"%PY%" vision_lab.py
exit /b 0

:build_fail
echo.
echo   [ERROR] Build failed. See messages above.
echo   Fix the code in vision\vision.c then try again.
echo.
pause
exit /b 1

:no_tk
echo.
echo   [ERROR] No Python with tkinter found.
echo.
echo   Need Python 3 with tcl/tk included.
echo   Checked: "python" on PATH, and USERPROFILE\anaconda3
echo.
echo   Install Python from python.org with "tcl/tk and IDLE" checked.
echo.
pause
exit /b 1
