@echo off
setlocal
set "AQUA_MODE="
if "%~1"=="" set "AQUA_MODE=all"
if /i "%~1"=="all" set "AQUA_MODE=all"
if /i "%~1"=="pilot" set "AQUA_MODE=pilot"
if /i "%~1"=="verify" set "AQUA_MODE=verify"
if /i "%~1"=="reproduce" set "AQUA_MODE=reproduce"
if /i "%~1"=="depth" set "AQUA_MODE=depth"
if not defined AQUA_MODE (
    echo Valid modes are all, verify, pilot, depth and reproduce.
    exit /b 2
)
pushd "%~dp0" || exit /b 2
wsl.exe -d Ubuntu-24.04 -u aqua-sim --exec python3 -B AQUA-HIVE-V0.3/pipeline.py %AQUA_MODE%
set "AQUA_EXIT=%ERRORLEVEL%"
echo.
if "%AQUA_EXIT%"=="3" echo Numerical qualification stopped the long 3D CFD stage. Review the printed output directory.
if "%AQUA_EXIT%"=="4" echo CFD cases completed. Held-out fleet calibration evidence is still pending.
if "%AQUA_EXIT%"=="2" echo Launch or setup failed. See AQUA-HIVE-V0.3\LAUNCH-GUIDE.md.
if "%~1"=="" pause
popd
exit /b %AQUA_EXIT%
