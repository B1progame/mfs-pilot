param([switch]$CheckOnly, [switch]$NoElevate)
# Guided launcher for MFS-Pilot: finds Python, prepares .venv, installs packages once, runs the wizard.
$ErrorActionPreference = 'Continue'
Set-Location -Path $PSScriptRoot
$env:PYTHONIOENCODING = 'utf-8'

function Say($m, $c = 'Cyan') { Write-Host $m -ForegroundColor $c }

Say '=== MFS-Pilot Start ===' 'Green'

# 0) Administrator-Rechte: MSFS nimmt SimConnect-Verbindungen nur von Programmen mit denselben Rechten an.
$isAdmin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $isAdmin -and -not $NoElevate) {
    Say 'Der Pilot braucht Administrator-Rechte, damit MSFS ihn per SimConnect akzeptiert.' 'Yellow'
    Say 'Gleich erscheint eine Windows-Abfrage (UAC). Bitte auf "Ja" klicken. Das Fenster oeffnet sich neu.' 'Yellow'
    $a = @('-NoProfile', '-ExecutionPolicy', 'Bypass', '-NoExit', '-File', ('"' + $PSCommandPath + '"'), '-NoElevate')
    if ($CheckOnly) { $a += '-CheckOnly' }
    try {
        Start-Process -FilePath 'powershell.exe' -ArgumentList $a -Verb RunAs -WorkingDirectory $PSScriptRoot
        exit 0
    } catch {
        Say 'Administrator-Rechte wurden nicht erteilt. Es geht trotzdem weiter, aber die Verbindung zu MSFS klappt nur, wenn MSFS auch ohne Administrator laeuft.' 'Yellow'
    }
}

# 1) Python 3.11+
$pyExe = $null
foreach ($cand in @(@('py', '-3'), @('python'))) {
    $cmd = Get-Command $cand[0] -ErrorAction SilentlyContinue
    if (-not $cmd) { continue }
    $extra = @(); if ($cand.Count -gt 1) { $extra = $cand[1..($cand.Count - 1)] }
    $v = & $cmd.Source @extra -c "import sys;print(int(sys.version_info>=(3,11)))" 2>$null
    if ($v -eq '1') { $pyExe = @($cmd.Source) + $extra; break }
}
if (-not $pyExe) {
    Say 'Python 3.11 oder neuer wurde nicht gefunden.' 'Red'
    Say 'So geht es: 1) https://www.python.org/downloads/ oeffnen  2) Python herunterladen und installieren'
    Say '            3) WICHTIG: Haken bei "Add python.exe to PATH" setzen  4) Diese Datei nochmal starten.'
    exit 1
}
Say ("Python gefunden: " + ($pyExe -join ' '))

# 2) venv
$venvPy = Join-Path $PSScriptRoot '.venv\Scripts\python.exe'
if (-not (Test-Path $venvPy)) {
    Say 'Erstelle eine eigene Python-Umgebung (.venv) ...'
    & $pyExe[0] @($pyExe[1..($pyExe.Count)] | Where-Object { $_ }) -m venv .venv
    if (-not (Test-Path $venvPy)) { Say 'Konnte .venv nicht erstellen.' 'Red'; exit 1 }
}

# 3) install once
& $venvPy -c "import numpy, SimConnect, mss, pytest, rapidocr_onnxruntime, paho.mqtt.client, cryptography" 2>$null
if ($LASTEXITCODE -ne 0) {
    if ($CheckOnly) {
        Say 'Pakete fehlen noch (wird beim normalen Start installiert).' 'Yellow'
    } else {
        Say 'Installiere Pakete (einmalig, kann einige Minuten dauern) ...'
        & $venvPy -m pip install --quiet --disable-pip-version-check -e ".[ocr,dev]"
        if ($LASTEXITCODE -ne 0) {
            Say 'Installation fehlgeschlagen. Internetverbindung pruefen und nochmal starten.' 'Red'
            exit 1
        }
        Say 'Pakete installiert.' 'Green'
    }
}

# 4) MSFS process + privilege check
$msfs = Get-Process -Name FlightSimulator2024, FlightSimulator, FlightSimulator2024_Steam -ErrorAction SilentlyContinue | Select-Object -First 1
$me = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
if ($msfs) {
    Say ("MSFS laeuft (" + $msfs.ProcessName + ").") 'Green'
    $msfsAdmin = $false
    try { $null = $msfs.MainModule } catch { $msfsAdmin = $true }
    if ($msfsAdmin -and -not $me) {
        Say 'WARNUNG: MSFS laeuft als Administrator, dieses Fenster nicht. Start-MFS-Pilot.cmd erneut starten und die Windows-Abfrage mit "Ja" bestaetigen.' 'Yellow'
    } elseif ($me -and -not $msfsAdmin) {
        Say 'Hinweis: Dieses Fenster hat Administrator-Rechte, MSFS nicht. Falls die Verbindung scheitert, MSFS ebenfalls als Administrator starten (Rechtsklick auf MSFS > Als Administrator ausfuehren).' 'Yellow'
    }
} else {
    Say 'MSFS laeuft gerade nicht (ok fuer Tests, fuer echte Fluege bitte starten).' 'Yellow'
}

# 5) wizard
$guidedArgs = @('-m', 'mfs_pilot.guided')
if ($CheckOnly) { $guidedArgs += '--check-only' }
& $venvPy @guidedArgs
exit $LASTEXITCODE
