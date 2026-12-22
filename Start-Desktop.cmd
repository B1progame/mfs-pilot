@echo off
rem Double-click: builds the desktop app if needed, then starts it (it asks for admin via UAC).
cd /d "%~dp0"
set "EXE=%~dp0MFS-Pilot.exe"
if not exist "%EXE%" (
  echo MFS-Pilot.exe fehlt - baue die App ...
  powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Build-Desktop.ps1"
)
if not exist "%EXE%" (
  echo.
  echo Die App konnte nicht gebaut werden. Siehe Meldung oben.
  pause
  exit /b 1
)
start "" "%EXE%"
