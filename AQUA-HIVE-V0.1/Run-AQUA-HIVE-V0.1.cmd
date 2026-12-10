@echo off
setlocal
pushd "%~dp0" || exit /b 2
where python >nul 2>nul
if errorlevel 1 (
    echo Python 3 is required.
    popd
    pause
    exit /b 2
)
python -B verify.py
if errorlevel 1 goto fail
python -B run.py batch --out reproduced-results
if errorlevel 1 goto fail
start "" "reproduced-results\playback.html"
echo Completed V0.1 in reproduced-results.
popd
pause
exit /b 0
:fail
echo V0.1 stopped with an error.
popd
pause
exit /b 1
