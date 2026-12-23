; MFS Pilot installer. Per user, never asks for administrator rights.
; Build (from the repo root, after cargo build --release):  ISCC /DAppVersion=0.3.0-beta.1 installer\mfs-pilot.iss
#ifndef AppVersion
  #define AppVersion "0.0.0-dev"
#endif

[Setup]
AppId={{7B6E1F4A-2C9D-4E8B-9A31-5D0C8F4B2E17}
AppName=MFS Pilot
AppVersion={#AppVersion}
AppVerName=MFS Pilot {#AppVersion}
AppPublisher=B1progame
AppPublisherURL=https://github.com/B1progame/mfs-pilot
SourceDir=..
OutputDir=dist
OutputBaseFilename=MFS-Pilot-Setup-{#AppVersion}
DefaultDirName={localappdata}\Programs\MFS-Pilot
DefaultGroupName=MFS Pilot
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
WizardStyle=modern
SetupIconFile=desktop\src-tauri\icons\icon.ico
UninstallDisplayIcon={app}\MFS-Pilot.exe
Compression=lzma2
SolidCompression=yes
; running processes are closed in [Code]
CloseApplications=no
SetupLogging=yes

[Languages]
Name: "en"; MessagesFile: "compiler:Default.isl"
Name: "de"; MessagesFile: "compiler:Languages\German.isl"

[CustomMessages]
en.SettingUp=Setting up Python and packages (a window shows the progress) ...
de.SettingUp=Python und Pakete werden eingerichtet (ein Fenster zeigt den Fortschritt) ...
en.SetupFailed=The setup of Python or the packages failed. Run this installer again to repair.%n%nLog file:%n%1
de.SetupFailed=Die Einrichtung von Python oder den Paketen ist fehlgeschlagen. Zum Reparieren den Installer erneut starten.%n%nProtokoll:%n%1
en.WillClose=A running MFS Pilot will be closed, including an active flight. Continue?
de.WillClose=Ein laufender MFS Pilot wird beendet, auch ein aktiver Flug. Fortfahren?
en.Repair=Repair Python environment
de.Repair=Python-Umgebung reparieren

[Tasks]
Name: "desktopicon"; Description: "{cm:CreateDesktopIcon}"; Flags: unchecked

[InstallDelete]
; no stale modules after an update; runs\, profiles\ and .venv stay
Type: filesandordirs; Name: "{app}\mfs_pilot"

[Files]
Source: "desktop\src-tauri\target\release\mfs-pilot-desktop.exe"; DestDir: "{app}"; DestName: "MFS-Pilot.exe"; Flags: ignoreversion
Source: "mfs_pilot\*"; DestDir: "{app}\mfs_pilot"; Excludes: "__pycache__,*.pyc"; Flags: recursesubdirs ignoreversion
Source: "native\*"; DestDir: "{app}\native"; Excludes: "__pycache__,node_modules"; Flags: recursesubdirs ignoreversion
Source: "examples\*"; DestDir: "{app}\examples"; Flags: ignoreversion
; user changes to profiles win over shipped ones
Source: "profiles\*.json"; DestDir: "{app}\profiles"; Flags: onlyifdoesntexist uninsneveruninstall
Source: "pyproject.toml"; DestDir: "{app}"; Flags: ignoreversion
Source: "Start-MFS-Pilot.cmd"; DestDir: "{app}"; Flags: ignoreversion
Source: "Start-MFS-Pilot.ps1"; DestDir: "{app}"; Flags: ignoreversion
Source: "README.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "ANLEITUNG.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "GUIDE.md"; DestDir: "{app}"; Flags: ignoreversion
Source: "installer\setup-env.ps1"; DestDir: "{app}\installer"; Flags: ignoreversion

[Icons]
Name: "{group}\MFS Pilot"; Filename: "{app}\MFS-Pilot.exe"; WorkingDir: "{app}"
Name: "{group}\{cm:Repair}"; Filename: "powershell.exe"; Parameters: "-NoProfile -ExecutionPolicy Bypass -NoExit -File ""{app}\installer\setup-env.ps1"""; WorkingDir: "{app}"
Name: "{group}\{cm:UninstallProgram,MFS Pilot}"; Filename: "{uninstallexe}"
Name: "{userdesktop}\MFS Pilot"; Filename: "{app}\MFS-Pilot.exe"; WorkingDir: "{app}"; Tasks: desktopicon

[Run]
Filename: "{app}\MFS-Pilot.exe"; WorkingDir: "{app}"; Description: "{cm:LaunchProgram,MFS Pilot}"; Flags: nowait postinstall skipifsilent; Check: SetupOk
; the auto-updater passes /RELAUNCH=1; relaunch even if pip failed, the app retries and reports it
Filename: "{app}\MFS-Pilot.exe"; WorkingDir: "{app}"; Flags: nowait skipifnotsilent; Check: IsRelaunch

[UninstallDelete]
Type: filesandordirs; Name: "{app}\.venv"
Type: filesandordirs; Name: "{app}\mfs_pilot"
Type: filesandordirs; Name: "{app}\mfs_pilot.egg-info"
Type: files; Name: "{app}\setup.log"

[Code]
var
  EnvFailed: Boolean;

function SetupOk: Boolean;
begin
  Result := not EnvFailed;
end;

function IsRelaunch: Boolean;
begin
  Result := ExpandConstant('{param:RELAUNCH|0}') = '1';
end;

procedure CloseRunning;
var
  Dir, Cmd: String;
  Code: Integer;
begin
  Dir := ExpandConstant('{app}');
  StringChangeEx(Dir, '''', '''''', True);
  // venv python.exe starts the base interpreter, so match the command line as well
  Cmd := 'Get-CimInstance Win32_Process | Where-Object { $_.ProcessId -ne $PID -and ' +
    '@(''MFS-Pilot.exe'',''python.exe'',''pythonw.exe'') -contains $_.Name -and ' +
    '($_.ExecutablePath -like ''' + Dir + '\*'' -or $_.CommandLine -like ''*' + Dir + '\*'') } | ' +
    'ForEach-Object { Stop-Process -Id $_.ProcessId -Force -ErrorAction SilentlyContinue }; Start-Sleep -Milliseconds 800';
  Exec('powershell.exe', '-NoProfile -Command "' + Cmd + '"', '', SW_HIDE, ewWaitUntilTerminated, Code);
end;

function PrepareToInstall(var NeedsRestart: Boolean): String;
begin
  Result := '';
  if FileExists(ExpandConstant('{app}\MFS-Pilot.exe')) then
  begin
    if SuppressibleMsgBox(CustomMessage('WillClose'), mbConfirmation, MB_OKCANCEL, IDOK) <> IDOK then
      Result := CustomMessage('WillClose')
    else
      CloseRunning;
  end;
end;

procedure CurStepChanged(CurStep: TSetupStep);
var
  Args: String;
  Code, Show: Integer;
begin
  if CurStep <> ssPostInstall then
    exit;
  WizardForm.StatusLabel.Caption := CustomMessage('SettingUp');
  Args := '-NoProfile -ExecutionPolicy Bypass -File "' + ExpandConstant('{app}\installer\setup-env.ps1') + '"';
  Show := SW_SHOWNORMAL;
  if WizardSilent then
  begin
    Args := Args + ' -Silent';
    Show := SW_HIDE;
  end;
  if not Exec('powershell.exe', Args, ExpandConstant('{app}'), Show, ewWaitUntilTerminated, Code) then
    Code := -1;
  if Code <> 0 then
  begin
    EnvFailed := True;
    Log('setup-env.ps1 failed with code ' + IntToStr(Code));
    SuppressibleMsgBox(FmtMessage(CustomMessage('SetupFailed'), [ExpandConstant('{app}\setup.log')]), mbError, MB_OK, IDOK);
  end;
end;

function GetCustomSetupExitCode: Integer;
begin
  if EnvFailed then
    Result := 10
  else
    Result := 0;
end;

procedure CurUninstallStepChanged(CurUninstallStep: TUninstallStep);
begin
  if CurUninstallStep = usUninstall then
    CloseRunning;
end;
