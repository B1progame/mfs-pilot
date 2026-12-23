# Sets up (or repairs) the Python environment of an installed MFS Pilot. Runs as the normal user, never elevates.
# Keep this file ASCII: Windows PowerShell 5.1 reads BOM-less files with the ANSI code page.
param(
    [string]$AppDir = (Split-Path -Parent $PSScriptRoot),
    [switch]$Silent
)

$ErrorActionPreference = 'Continue'
$ProgressPreference = 'SilentlyContinue'
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12
$env:PYTHONIOENCODING = 'utf-8'

$PyUrl = 'https://www.python.org/ftp/python/3.12.10/python-3.12.10-amd64.exe'
$PySha256 = '67b5635e80ea51072b87941312d00ec8927c4db9ba18938f7ad2d27b328b95fb'
$WebViewUrl = 'https://go.microsoft.com/fwlink/p/?LinkId=2124703'
# rapidocr-onnxruntime has no release for Python 3.13+
$PyOk = "import struct,sys; sys.exit(0 if (3,11)<=sys.version_info[:2]<(3,13) and struct.calcsize('P')==8 else 3)"

$Log = Join-Path $AppDir 'setup.log'
Set-Content -Path $Log -Value ("MFS Pilot setup " + (Get-Date -Format s)) -Encoding UTF8

function Say([string]$m, [string]$c = 'Cyan') {
    Write-Host $m -ForegroundColor $c
    Add-Content -Path $Log -Value $m -Encoding UTF8
}
function Run([string]$exe, [string[]]$a) {
    & $exe @a 2>&1 | ForEach-Object { Say "$_" 'Gray' }
    return $LASTEXITCODE
}
function Test-Python([string]$exe) {
    if (-not $exe -or -not (Test-Path $exe)) { return $false }
    if ($exe -like '*\WindowsApps\*') { return $false }
    & $exe -c $PyOk 2>$null
    return ($LASTEXITCODE -eq 0)
}
function Find-Python {
    foreach ($v in '3.12', '3.11') {
        foreach ($hive in 'HKCU:', 'HKLM:') {
            $key = "$hive\SOFTWARE\Python\PythonCore\$v\InstallPath"
            if (Test-Path $key) {
                $dir = (Get-Item $key).GetValue('')
                if ($dir) { $p = Join-Path $dir 'python.exe'; if (Test-Python $p) { return $p } }
            }
        }
    }
    foreach ($c in (Get-Command python.exe -All -ErrorAction SilentlyContinue)) {
        if (Test-Python $c.Source) { return $c.Source }
    }
    return $null
}
function Get-Signed([string]$url, [string]$file, [string]$signer) {
    if (-not $url.StartsWith('https://')) { throw "Refusing non-HTTPS download: $url" }
    Say "Downloading $url"
    Invoke-WebRequest -Uri $url -OutFile $file -UseBasicParsing -ErrorAction Stop
    $s = Get-AuthenticodeSignature $file
    if ($s.Status -ne 'Valid' -or $s.SignerCertificate.Subject -notmatch $signer) {
        Remove-Item $file -Force
        throw "Signature check failed for $url ($($s.Status))"
    }
}

try {
    $tmp = Join-Path ([IO.Path]::GetTempPath()) ('mfs-pilot-setup-' + [Guid]::NewGuid().ToString('N'))
    New-Item -ItemType Directory -Path $tmp | Out-Null
    Set-Location $AppDir

    Say '[1/4] Python'
    $venv = Join-Path $AppDir '.venv'
    $venvPy = Join-Path $venv 'Scripts\python.exe'
    if (-not (Test-Python $venvPy)) {
        if (Test-Path $venv) { Say 'Existing .venv is unusable, rebuilding it.' 'Yellow'; Remove-Item $venv -Recurse -Force -ErrorAction Stop }
        $py = Find-Python
        if (-not $py) {
            Say 'No 64-bit Python 3.11/3.12 found. Installing Python 3.12 for this user.'
            $exe = Join-Path $tmp 'python-setup.exe'
            Get-Signed $PyUrl $exe 'Python Software Foundation'
            if ((Get-FileHash $exe -Algorithm SHA256).Hash -ne $PySha256) { throw 'SHA-256 of the Python installer does not match.' }
            $p = Start-Process $exe -Wait -PassThru -ArgumentList '/quiet', 'InstallAllUsers=0', 'PrependPath=0', 'Include_launcher=0', 'Include_test=0', 'Include_doc=0', 'Shortcuts=0'
            if ($p.ExitCode -ne 0) { throw "Python installer failed with exit code $($p.ExitCode)." }
            $py = Find-Python
            if (-not $py) { throw 'Python was installed but cannot be found.' }
        }
        Say "Using $py"
        if ((Run $py @('-m', 'venv', $venv)) -ne 0 -or -not (Test-Path $venvPy)) { throw 'Could not create .venv.' }
    }

    Say '[2/4] Python packages (can take several minutes)'
    $depsCode = "import hashlib,json,tomllib; p=tomllib.load(open('pyproject.toml','rb'))['project']; print(hashlib.sha256(json.dumps([p.get('dependencies'),p.get('optional-dependencies',{}).get('ocr')]).encode()).hexdigest())"
    $deps = (& $venvPy -c $depsCode)
    $stamp = Join-Path $venv '.mfs-deps.sha256'
    $core = 'import numpy, SimConnect, mss, win32api, paho.mqtt.client, cryptography, segno, mfs_pilot'
    $current = (Test-Path $stamp) -and ((Get-Content $stamp -TotalCount 1) -eq $deps)
    if ($current) { & $venvPy -c $core 2>$null; $current = ($LASTEXITCODE -eq 0) }
    if ($current) {
        Say 'Dependencies unchanged, pip skipped.'
    } else {
        if ((Run $venvPy @('-m', 'pip', 'install', '--disable-pip-version-check', '-e', '.[ocr]')) -ne 0) {
            throw 'pip install failed. Check the internet connection and run the setup again.'
        }
        if ((Run $venvPy @('-c', $core)) -ne 0) { throw 'The installed packages cannot be imported.' }
        Set-Content -Path $stamp -Value $deps -Encoding ASCII
    }
    if ((Run $venvPy @('-c', 'import rapidocr_onnxruntime')) -ne 0) {
        Say 'WARNING: screen text recognition does not load. Install the Microsoft Visual C++ 2015-2022 Redistributable (x64).' 'Yellow'
    }

    Say '[3/4] WebView2 runtime'
    $id = '{F3017226-FE2A-4295-8BDF-00C3A9A7E4C5}'
    $found = "HKLM:\SOFTWARE\WOW6432Node\Microsoft\EdgeUpdate\Clients\$id", "HKLM:\SOFTWARE\Microsoft\EdgeUpdate\Clients\$id", "HKCU:\Software\Microsoft\EdgeUpdate\Clients\$id" |
        Where-Object { $pv = (Get-ItemProperty $_ -ErrorAction SilentlyContinue).pv; $pv -and $pv -ne '0.0.0.0' }
    if ($found) {
        Say 'WebView2 is present.'
    } else {
        $exe = Join-Path $tmp 'webview2-setup.exe'
        Get-Signed $WebViewUrl $exe 'Microsoft Corporation'
        $p = Start-Process $exe -Wait -PassThru -ArgumentList '/silent', '/install'
        if ($p.ExitCode -ne 0) { throw "WebView2 installation failed with exit code $($p.ExitCode)." }
    }

    Say '[4/4] SimConnect'
    # The PyPI wheel ships an old SimConnect.dll: enough to connect and fly, but without the facility
    # (airport data) functions. Those need the MSFS 2024 SDK DLL, which is not ours to redistribute.
    $sdk = @($env:MSFS2024_SIMCONNECT_DLL, $env:MSFS_SIMCONNECT_DLL, 'C:\MSFS 2024 SDK\SimConnect SDK\lib\SimConnect.dll') |
        Where-Object { $_ -and (Test-Path $_) } | Select-Object -First 1
    if ($sdk) {
        Say "MSFS SDK SimConnect.dll found: $sdk"
    } else {
        Say 'NOTE: MSFS 2024 SDK not found. Airport search needs it. In MSFS enable Developer Mode, then Help > SDK Installer.' 'Yellow'
    }

    Say 'Setup finished.' 'Green'
    Remove-Item $tmp -Recurse -Force -ErrorAction SilentlyContinue
    exit 0
} catch {
    Say ("ERROR: " + $_.Exception.Message) 'Red'
    Say "Log: $Log" 'Red'
    if ($tmp) { Remove-Item $tmp -Recurse -Force -ErrorAction SilentlyContinue }
    if (-not $Silent) { Start-Sleep -Seconds 8 }
    exit 1
}
