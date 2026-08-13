@echo off
REM Stops the local preview server (default port 8765).
REM
REM   stop-server.cmd        -> stop the server on 8765
REM   stop-server.cmd 9000   -> stop the server on another port
REM
REM The autostart copy runs windowless, so there is no console to Ctrl+C.
REM This is how you stop it without hunting through Task Manager.

setlocal
set "PORT=8765"
if not "%~1"=="" set "PORT=%~1"

set "FOUND="
for /f "tokens=5" %%P in ('netstat -ano ^| findstr /R /C:":%PORT% .*LISTENING"') do (
    set "FOUND=1"
    echo Stopping PID %%P on port %PORT% ...
    taskkill /F /PID %%P >nul 2>&1
)

if not defined FOUND (
    echo Nothing is listening on port %PORT%.
) else (
    echo Done.
)

endlocal
