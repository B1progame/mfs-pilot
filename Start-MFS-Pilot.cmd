@echo off
rem Double-click to start the guided MFS-Pilot launcher.
cd /d "%~dp0"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Start-MFS-Pilot.ps1" %*
echo.
echo Fertig. Druecke eine Taste zum Schliessen ...
pause >nul
