@echo off
setlocal
pushd "%~dp0.." || exit /b 2
if not exist "AQUA-HIVE-V0.1\verify.py" (
    echo Extract the full release beside this folder.
    popd
    pause
    exit /b 2
)
set "AQUA_MODE=%~1"
if not defined AQUA_MODE set "AQUA_MODE=all"
wsl.exe -d Ubuntu-24.04 -u aqua-sim --exec python3 -B AQUA-HIVE-V0.3/pipeline.py %AQUA_MODE%
set "AQUA_EXIT=%ERRORLEVEL%"
echo.
echo V0.3 finished with status %AQUA_EXIT%.
popd
if "%~1"=="" pause
exit /b %AQUA_EXIT%
