@echo off
setlocal EnableExtensions

rem Run from the project directory even when started by double-click.
cd /d "%~dp0"

set "HEX=%CD%\Debug\E01_gpio_demo.hex"
set "LOG=%CD%\Debug\flash.log"
set "DEVICE_ID=0"

rem Machine-local overrides (not tracked). Optional; only needed when AURIX
rem Studio is installed somewhere other than the two probed drives below.
if exist "%CD%\local_config.bat" call "%CD%\local_config.bat"

rem Resolve AURIXFlasher.exe: local_config.bat, then AURIX_STUDIO, then C:, then D:.
if not defined FLASHER if defined AURIX_STUDIO (
    set "FLASHER=%AURIX_STUDIO%\tools\AurixFlasherSoftwareTool_v3.0.4\AURIXFlasher.exe"
)
if not defined FLASHER (
    set "FLASHER=C:\Infineon\AURIX-Studio-1.10.10\tools\AurixFlasherSoftwareTool_v3.0.4\AURIXFlasher.exe"
)
if not exist "%FLASHER%" (
    set "FLASHER=D:\Infineon\AURIX-Studio-1.10.10\tools\AurixFlasherSoftwareTool_v3.0.4\AURIXFlasher.exe"
)

rem Seed the untracked config header on a fresh clone so the build cannot fail
rem on a missing include. Existing copies are never overwritten.
if not exist "code\app_config.h" (
    copy /Y "code\app_config.example.h" "code\app_config.h" >nul
)

if not exist "%FLASHER%" (
    echo [ERROR] AURIX Flasher was not found.
    echo         Tried AURIX_STUDIO, then C: and D:.
    echo         Set AURIX_STUDIO, or create local_config.bat beside this
    echo         script holding:  set "FLASHER=^<full path^>"
    endlocal
    exit /b 1
)

if not exist "%HEX%" (
    echo [ERROR] HEX file was not found:
    echo         "%HEX%"
    echo.
    echo Run build_headless.bat first.
    endlocal
    exit /b 1
)

if not exist "%CD%\Debug" mkdir "%CD%\Debug"

echo AURIX TC264 flashing started.
echo HEX: "%HEX%"
echo Device ID: %DEVICE_ID%
echo.
echo Connect the powered board through its DAP/DEBUG interface.
echo Do not disconnect the board while flashing.
echo.

"%FLASHER%" ^
  -hex "%HEX%" ^
  -id "%DEVICE_ID%" ^
  -erase on ^
  -prog on ^
  -ver on ^
  -connect 6 ^
  -start on ^
  -log "%LOG%"

set "RESULT=%ERRORLEVEL%"

if not "%RESULT%"=="0" (
    echo.
    echo [ERROR] Flash failed with exit code %RESULT%.
    echo Log file:
    echo "%LOG%"
    endlocal
    exit /b %RESULT%
)

echo.
echo Flash completed successfully.
echo Verification completed successfully.
echo Log file:
echo "%LOG%"

endlocal

pause

exit /b 0
