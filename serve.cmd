@echo off
REM Local preview server for the docs/ folder.
REM
REM   serve.cmd            -> 127.0.0.1 only (default; nobody else can reach it)
REM   serve.cmd lan        -> 0.0.0.0, reachable from other devices on the network
REM   serve.cmd lan 9000   -> ...on a specific port
REM
REM Why a server at all: opening the pages with file:// makes the browser block
REM fetch(), so "load sample data" fails. The file picker still works, but the
REM sample button needs a real origin.

setlocal

set "BIND=127.0.0.1"
set "PORT=8765"

if /I "%~1"=="lan" (
    set "BIND=0.0.0.0"
    if not "%~2"=="" set "PORT=%~2"
) else (
    if not "%~1"=="" set "PORT=%~1"
)

REM Prefer the py launcher; fall back to python on PATH.
set "PY=py -3"
where py >nul 2>&1 || set "PY=python"

pushd "%~dp0docs" || (
    echo [error] docs folder not found next to this script.
    pause
    exit /b 1
)

REM Refuse to start a second copy on the same port -- two servers on one port
REM produces confusing "sometimes it works" behaviour.
netstat -ano | findstr /R /C:":%PORT% .*LISTENING" >nul 2>&1
if not errorlevel 1 (
    echo [info] Port %PORT% is already serving. Opening the browser only.
    start "" "http://127.0.0.1:%PORT%/"
    popd
    exit /b 0
)

echo.
echo   IoT lab preview
echo   ---------------
echo   Serving : %~dp0docs
echo   Local   : http://127.0.0.1:%PORT%/
if "%BIND%"=="0.0.0.0" (
    echo   Network : reachable from other devices on this network
    echo             ^(run  ipconfig  to find this machine's address^)
    echo.
    echo   [warning] LAN mode exposes this folder to everyone on the network.
    echo             Use it for a workshop, then close the window afterwards.
)
echo.
echo   Ctrl+C to stop.
echo.

start "" "http://127.0.0.1:%PORT%/"
%PY% -m http.server %PORT% --bind %BIND%

popd
endlocal
