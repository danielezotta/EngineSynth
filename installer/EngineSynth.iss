; The Setup program, built by release.ps1 with Inno Setup 6.4 or later. Per user, no administrator rights.
; It copies the package to the program folder and runs its install.ps1 for each simulator ticked on the Simulators page,
; so everything done to a game is in installer\sims. The chosen folders are kept in HKCU\Software\Engine Synth\Sims:
; running a newer Setup (or update.ps1) updates the same simulators, unticking one takes Engine Synth out of it.
; Unattended: /SILENT [/RbrDir="C:\Richard Burns Rally"] [/AcDir="..."]; without folders, those of the last run, else all found.
; Exit code 10: the program is installed, but a simulator could not be set up.

#define AppName "Engine Synth"

[Setup]
AppId={{6B0B7C39-5B0E-4C7B-9E51-3C1D6A8F2E47}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisherURL=https://github.com/{#Repository}
AppUpdatesURL=https://github.com/{#Repository}/releases
DefaultDirName={autopf}\{#AppName}
DisableProgramGroupPage=yes
DefaultGroupName={#AppName}
PrivilegesRequired=lowest
MinVersion=10.0
LicenseFile={#Stage}\LICENSE
OutputDir={#Output}
OutputBaseFilename=EngineSynth-Setup-{#AppVersion}
VersionInfoVersion={#AppVersion}
UninstallDisplayIcon={app}\dist\Tester\EngineSoundTester.exe
WizardStyle=modern
SolidCompression=yes

[Files]
; The scripts first: the Simulators page runs them from {tmp} to find the games.
Source: "{#Stage}\install.ps1"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#Stage}\installer\*"; DestDir: "{app}\installer"; Flags: ignoreversion recursesubdirs
Source: "{#Stage}\*"; DestDir: "{app}"; Excludes: "\install.ps1,\installer\*,\dist\Tester\presets\*"; Flags: ignoreversion recursesubdirs

[InstallDelete]
; Presets a newer version no longer ships.
Type: files; Name: "{app}\presets\*.ini"
Type: files; Name: "{app}\dist\RBR\Plugins\EngineSynth\presets\*.ini"

[Icons]
Name: "{group}\Engine Synth Tester"; Filename: "{app}\dist\Tester\EngineSoundTester.exe"
Name: "{group}\Check for updates"; Filename: "{sysnative}\WindowsPowerShell\v1.0\powershell.exe"; Parameters: "-NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File ""{app}\update.ps1"""; IconFilename: "{app}\dist\Tester\EngineSoundTester.exe"
Name: "{group}\Uninstall Engine Synth"; Filename: "{uninstallexe}"

[Run]
Filename: "{app}\dist\Tester\EngineSoundTester.exe"; Description: "Open the sound tester"; Flags: nowait postinstall skipifsilent unchecked

[Code]
const
  SimsKey = 'Software\Engine Synth\Sims';

type
  TSim = record
    Id, Name, Exe, Arg: String;   { Arg: the folder parameter, of install.ps1 and of this Setup }
    Tick: TNewCheckBox;
    Dir: TNewEdit;
  end;

var
  Sims: array of TSim;
  SimPage: TWizardPage;
  Failed: Boolean;

procedure AddSim(Id, Name, Exe, Arg: String);
var
  N: Integer;
begin
  N := GetArrayLength(Sims);
  SetArrayLength(Sims, N + 1);
  Sims[N].Id := Id;
  Sims[N].Name := Name;
  Sims[N].Exe := Exe;
  Sims[N].Arg := Arg;
end;

{ A new simulator: its file in installer\sims, its folder parameter in install.ps1, and a line here. }
procedure ListSims;
begin
  AddSim('rbr', 'Richard Burns Rally (RallySimFans)', 'RichardBurnsRally_SSE.exe', 'RbrDir');
  AddSim('assetto-corsa', 'Assetto Corsa', 'acs.exe', 'AcDir');
end;

{ Runs install.ps1; Output is what it printed. }
function RunScript(Script, Args: String; var Output: TArrayOfString): Boolean;
var
  Code, I: Integer;
  Text: TExecOutput;
begin
  Result := False;
  SetArrayLength(Output, 0);
  try
    Result := ExecAndCaptureOutput(ExpandConstant('{sysnative}\WindowsPowerShell\v1.0\powershell.exe'),
      '-NoProfile -ExecutionPolicy Bypass -File "' + Script + '" ' + Args, '', SW_HIDE, ewWaitUntilTerminated, Code, Text) and (Code = 0);
    Output := Text.StdOut;
  except
    Log(GetExceptionMessage);
  end;
  for I := 0 to GetArrayLength(Output) - 1 do Log('  ' + Output[I]);
end;

{ Installs into (or removes from) one simulator. A refusal, such as the game still running, can be retried. }
function SetUpSim(Sim: TSim; Dir, Args: String): Boolean;
var
  Output: TArrayOfString;
  Why: String;
  I: Integer;
begin
  repeat
    Result := RunScript(ExpandConstant('{app}\install.ps1'), '-' + Sim.Arg + ' "' + RemoveBackslashUnlessRoot(Dir) + '" ' + Args, Output);
    if Result then Exit;
    Why := 'install.ps1 failed; the setup log has the details.';
    for I := 0 to GetArrayLength(Output) - 1 do
      if Pos('ERROR: ', Output[I]) = 1 then Why := Copy(Output[I], 8, Length(Output[I]));
  until SuppressibleMsgBox(Sim.Name + ':' + #13#10#13#10 + Why, mbError, MB_RETRYCANCEL, IDCANCEL) <> IDRETRY;
end;

procedure BrowseClick(Sender: TObject);
var
  I: Integer;
  Dir: String;
begin
  I := TNewButton(Sender).Tag;
  Dir := Sims[I].Dir.Text;
  if BrowseForFolder('Folder with ' + Sims[I].Exe + ':', Dir, False) then begin
    Sims[I].Dir.Text := Dir;
    Sims[I].Tick.Checked := True;
  end;
end;

procedure InitializeWizard;
var
  Found: TArrayOfString;
  Browse: TNewButton;
  I, J, Y: Integer;
  Given, Dir: String;
  AnyGiven, Before: Boolean;
begin
  ListSims;
  SimPage := CreateCustomPage(wpSelectDir, 'Simulators', 'Which simulators should Engine Synth play in?');
  ExtractTemporaryFiles('{app}\install.ps1');
  ExtractTemporaryFiles('{app}\installer\*');
  RunScript(ExpandConstant('{tmp}\{{app}\install.ps1'), '-Detect', Found);

  Before := RegKeyExists(HKCU, SimsKey);
  AnyGiven := False;
  for I := 0 to GetArrayLength(Sims) - 1 do
    if ExpandConstant('{param:' + Sims[I].Arg + '|}') <> '' then AnyGiven := True;

  Y := 0;
  for I := 0 to GetArrayLength(Sims) - 1 do begin
    Sims[I].Tick := TNewCheckBox.Create(SimPage);
    Sims[I].Tick.Parent := SimPage.Surface;
    Sims[I].Tick.SetBounds(0, Y, SimPage.SurfaceWidth, ScaleY(20));
    Sims[I].Tick.Caption := Sims[I].Name;
    Y := Y + ScaleY(24);

    Browse := TNewButton.Create(SimPage);
    Browse.Parent := SimPage.Surface;
    Browse.SetBounds(SimPage.SurfaceWidth - ScaleX(80), Y - ScaleY(1), ScaleX(80), ScaleY(25));
    Browse.Anchors := [akTop, akRight];
    Browse.Caption := 'Browse...';
    Browse.Tag := I;
    Browse.OnClick := @BrowseClick;

    Sims[I].Dir := TNewEdit.Create(SimPage);
    Sims[I].Dir.Parent := SimPage.Surface;
    Sims[I].Dir.SetBounds(ScaleX(18), Y, SimPage.SurfaceWidth - ScaleX(108), ScaleY(23));
    Sims[I].Dir.Anchors := [akLeft, akTop, akRight];
    Y := Y + ScaleY(40);

    { The folder: from the command line, else the last run's, else the one found. }
    for J := 0 to GetArrayLength(Found) - 1 do
      if Pos(Sims[I].Id + '=', Found[J]) = 1 then
        Sims[I].Dir.Text := Copy(Found[J], Length(Sims[I].Id) + 2, Length(Found[J]));
    Sims[I].Tick.Checked := not Before and (Sims[I].Dir.Text <> '');
    if RegQueryStringValue(HKCU, SimsKey, Sims[I].Id, Dir) then begin
      Sims[I].Dir.Text := Dir;
      Sims[I].Tick.Checked := True;
    end;
    if AnyGiven then begin
      Given := ExpandConstant('{param:' + Sims[I].Arg + '|}');
      Sims[I].Tick.Checked := Given <> '';
      if Given <> '' then Sims[I].Dir.Text := Given;
    end;
  end;
end;

function NextButtonClick(CurPageID: Integer): Boolean;
var
  I: Integer;
begin
  Result := True;
  if CurPageID <> SimPage.ID then Exit;
  for I := 0 to GetArrayLength(Sims) - 1 do
    if Sims[I].Tick.Checked and not FileExists(AddBackslash(Sims[I].Dir.Text) + Sims[I].Exe) then begin
      SuppressibleMsgBox(Sims[I].Name + ': there is no ' + Sims[I].Exe + ' in' + #13#10 + Sims[I].Dir.Text, mbError, MB_OK, IDOK);
      Result := False;
      Exit;
    end;
end;

function UpdateReadyMemo(Space, NewLine, MemoUserInfoInfo, MemoDirInfo, MemoTypeInfo, MemoComponentsInfo, MemoGroupInfo, MemoTasksInfo: String): String;
var
  I: Integer;
  Dir: String;
begin
  Result := MemoDirInfo + NewLine + NewLine + 'Simulators:';
  for I := 0 to GetArrayLength(Sims) - 1 do
    if Sims[I].Tick.Checked then
      Result := Result + NewLine + Space + Sims[I].Name + ': ' + Sims[I].Dir.Text
    else if RegQueryStringValue(HKCU, SimsKey, Sims[I].Id, Dir) then
      Result := Result + NewLine + Space + Sims[I].Name + ': remove from ' + Dir;
end;

procedure CurStepChanged(CurStep: TSetupStep);
var
  I: Integer;
  Old, Dir: String;
  Output: TArrayOfString;
begin
  if CurStep <> ssPostInstall then Exit;
  RunScript(ExpandConstant('{app}\install.ps1'), '-Tester', Output);
  for I := 0 to GetArrayLength(Sims) - 1 do begin
    Dir := '';
    if Sims[I].Tick.Checked then Dir := RemoveBackslashUnlessRoot(Sims[I].Dir.Text);
    if RegQueryStringValue(HKCU, SimsKey, Sims[I].Id, Old) and (CompareText(Old, Dir) <> 0) then
      if not FileExists(AddBackslash(Old) + Sims[I].Exe) or SetUpSim(Sims[I], Old, '-Uninstall') then
        RegDeleteValue(HKCU, SimsKey, Sims[I].Id)
      else
        Failed := True;
    if Dir <> '' then
      if SetUpSim(Sims[I], Dir, '') then RegWriteStringValue(HKCU, SimsKey, Sims[I].Id, Dir)
      else Failed := True;
  end;
  { Kept even when empty: no simulator is a choice too. }
  RegWriteStringValue(HKCU, SimsKey, '', '');
end;

function GetCustomSetupExitCode: Integer;
begin
  Result := 0;
  if Failed then Result := 10;
end;

procedure CurUninstallStepChanged(CurUninstallStep: TUninstallStep);
var
  I: Integer;
  Dir: String;
  Output: TArrayOfString;
begin
  if CurUninstallStep <> usUninstall then Exit;
  ListSims;
  for I := 0 to GetArrayLength(Sims) - 1 do
    if RegQueryStringValue(HKCU, SimsKey, Sims[I].Id, Dir) and FileExists(AddBackslash(Dir) + Sims[I].Exe) then
      SetUpSim(Sims[I], Dir, '-Uninstall');
  RunScript(ExpandConstant('{app}\install.ps1'), '-Tester -Uninstall', Output);
  RegDeleteKeyIncludingSubkeys(HKCU, SimsKey);
  RegDeleteKeyIfEmpty(HKCU, 'Software\Engine Synth');
end;
