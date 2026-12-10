@echo off
setlocal
pushd "%~dp0.." || exit /b 2
if not exist "AQUA-HIVE-V0.1\verify.py" (
    echo Extract the full release beside this folder.
    popd
    pause
    exit /b 2
)
wsl.exe -d Ubuntu-24.04 -u aqua-sim --exec python3 -B AQUA-HIVE-V0.3/pipeline.py all
set "AQUA_EXIT=%ERRORLEVEL%"
echo.
echo V0.3 finished with status %AQUA_EXIT%.
popd
pause
exit /b %AQUA_EXIT%
