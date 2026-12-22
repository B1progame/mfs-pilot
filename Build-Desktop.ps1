# Builds the desktop app (release exe, no installer) gently: 2 jobs, BelowNormal priority.
# Result: desktop\src-tauri\target\release\mfs-pilot-desktop.exe, copied to .\MFS-Pilot.exe
param([switch]$Quiet)
$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$tauri = Join-Path $root 'desktop\src-tauri'
$exe = Join-Path $tauri 'target\release\mfs-pilot-desktop.exe'

if (-not (Get-Command cargo -ErrorAction SilentlyContinue)) {
    Write-Host 'Rust (cargo) fehlt. Installieren: https://rustup.rs  -  danach dieses Skript erneut starten.' -ForegroundColor Red
    exit 2
}
$env:CARGO_BUILD_JOBS = '2'
Write-Host 'Baue MFS Pilot Desktop (release, 2 Jobs, niedrige Prioritaet) - das dauert beim ersten Mal einige Minuten ...'
$started = Get-Date
$p = Start-Process cargo -ArgumentList 'build', '--release' -WorkingDirectory $tauri -NoNewWindow -PassThru
$null = $p.Handle   # cache the handle, otherwise ExitCode can come back empty
try { $p.PriorityClass = 'BelowNormal' } catch {}
$p.WaitForExit()
$p.Refresh()
$fresh = (Test-Path $exe) -and ((Get-Item $exe).LastWriteTime -ge $started.AddMinutes(-1) -or $p.ExitCode -eq 0)
$bad = ($null -ne $p.ExitCode) -and ($p.ExitCode -ne 0)
if ($bad -or -not $fresh) {
    Write-Host "Build fehlgeschlagen (Exit $($p.ExitCode)). Oben steht der Grund." -ForegroundColor Red
    exit 1
}
Copy-Item $exe (Join-Path $root 'MFS-Pilot.exe') -Force
Write-Host "Fertig: $root\MFS-Pilot.exe" -ForegroundColor Green
