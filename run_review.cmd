@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not exist ".venv\Scripts\python.exe" (
    echo See README.md for setup.
    pause
    exit /b 1
)
if /i "%~1"=="--video" (
    ".venv\Scripts\python.exe" -u pick_place.py %*
) else (
    ".venv\Scripts\python.exe" -u gland_cell.py --manual %*
)
set "demo_exit=%errorlevel%"
popd
if not "%demo_exit%"=="0" pause
exit /b %demo_exit%
