@echo off
setlocal
pushd "%~dp0" || exit /b 2
wsl.exe -d Ubuntu-24.04 -u aqua-sim --exec bash run_all.sh
set "AQUA_EXIT=%ERRORLEVEL%"
echo.
echo V0.2 finished with status %AQUA_EXIT%.
popd
pause
exit /b %AQUA_EXIT%
