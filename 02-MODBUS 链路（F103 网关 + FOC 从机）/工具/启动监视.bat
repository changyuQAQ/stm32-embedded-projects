@echo off
rem ==========================================================================
rem  FOC monitor launcher -- MUST stay pure ASCII.
rem
rem  cmd.exe reads .bat with the system code page (GBK on this machine), so any
rem  Chinese byte in here turns into "not recognized as a command".
rem  The path is derived from %~dp0 (expanded by cmd, never decoded), which is
rem  why the Chinese project path still works.
rem
rem  Why this launcher hardcodes the 32-bit interpreter:
rem    ControlCAN.dll (CANalyst-II) is x86. A 64-bit python loading it fails
rem    with WinError 193 before any of our code runs.
rem
rem  Why this launcher opens the browser itself:
rem    Inside python, webbrowser.open / os.startfile return True but the browser
rem    never actually starts, so the window simply never appears ("no UI").
rem    "start" from cmd does work, so python now publishes its real URL into
rem    %TEMP% and this batch file opens it.
rem ==========================================================================
rem  Why the interpreter lives in .\_py32 and not somewhere global:
rem    the archive must be self-contained -- copy this project folder to any
rem    machine, double-click, and it works. It used to sit in ..\..\CAN\_tools;
rem    it now belongs to the project that actually needs it.
setlocal
set "HERE=%~dp0"
set "PY=%HERE%_py32\python.exe"

if not exist "%PY%" (
  echo [ERROR] 32-bit python not found:
  echo     %PY%
  echo.
  echo ControlCAN.dll is x86, so a 64-bit python cannot be used.
  pause
  exit /b 1
)

rem URL handshake file: next to this .bat, so both sides always agree on the
rem path (no %TEMP% guessing, no tempfile module involved)
set "URLFILE=%HERE%.ui_url"
if exist "%URLFILE%" del "%URLFILE%" >nul 2>&1
set "FOC_UI_URL_FILE=%URLFILE%"

rem /k keeps the console -- and the error message -- visible if python dies early
start "FOC monitor" cmd /k ""%PY%" "%HERE%foc_monitor.py" --no-browser %*"

rem wait up to 20 s for the server to publish its real URL
rem (ping, not timeout: "timeout" gets hijacked by other tools on PATH)
set /a N=0
:wait
if exist "%URLFILE%" goto open
set /a N+=1
if %N% geq 20 goto fail
ping -n 2 127.0.0.1 >nul 2>&1
goto wait

:open
set "URL="
set /p URL=<"%URLFILE%"
if "%URL%"=="" goto fail
echo Opening %URL%
start "" "%URL%"
del "%URLFILE%" >nul 2>&1
exit /b 0

:fail
echo.
echo [WARN] the web UI did not come up within 20 s.
echo        Read the "FOC monitor" window for the real error.
echo        Most common cause: CANalyst-II is already opened by another
echo        program (CANTest / CANalyst.exe / a previous run of this tool).
echo        To look at the UI without hardware, run:  %~nx0 --sim
pause
exit /b 1
