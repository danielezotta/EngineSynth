# The Setup program against disposable game folders in %TEMP%: install, update, drop one sim, refuse a wrong folder,
# uninstall. Run it after release.ps1. It uses the real Setup, so it stops if Engine Synth is installed on this PC.
$ErrorActionPreference = 'Stop'
$root = Split-Path (Split-Path $PSScriptRoot)
$version = (Import-PowerShellDataFile "$root\installer\product.psd1").Version
$setup = "$root\dist\Release\EngineSynth-Setup-$version.exe"
$key = 'HKCU:\Software\Engine Synth\Sims'
if (Test-Path $key) { throw 'Engine Synth is installed on this PC: this test would replace it.' }

$fail = 0
function Check([bool]$ok, [string]$what, [string]$detail) {
    Write-Host ("{0}  {1}: {2}" -f ($(if ($ok) { 'PASS' } else { 'FAIL' })), $what, $detail)
    if (-not $ok) { $script:fail++ }
}
$temp = Join-Path ([System.IO.Path]::GetTempPath()) ('EngineSynthSetupTest_' + [guid]::NewGuid().ToString('N').Substring(0, 8))
$app = "$temp\Engine Synth"; $rbr = "$temp\Richard Burns Rally"; $ac = "$temp\assetto corsa"
function Run-Setup([string]$log) {
    $p = Start-Process $setup (@('/VERYSILENT', '/SUPPRESSMSGBOXES', '/NOICONS', "/DIR=`"$app`"", "/LOG=`"$temp\$log.log`"") + $args) -Wait -PassThru
    $p.ExitCode
}
New-Item -ItemType Directory -Force "$rbr\Plugins", "$ac\apps\python\Chat" | Out-Null
try {
    Set-Content "$rbr\RichardBurnsRally_SSE.exe", "$ac\acs.exe" ''
    Set-Content "$rbr\RichardBurnsRally.ini" "[NGP]`r`nudpTelemetryEndpoints=127.0.0.1:6776"
    Set-Content "$rbr\rallysimfans_personal.ini" "[car106]`r`nfmod_mastervolume=0.8"
    $dll = "$rbr\Plugins\EngineSynth.dll"
    $acApp = "$ac\apps\python\EngineSynthAC\EngineSynthAC.exe"
    $tuned = "$rbr\Plugins\EngineSynth\presets\skoda_fabia_rs_rally2.ini"
    $testerTuned = "$app\dist\Tester\presets\lancia_stratos_hf.ini"

    $code = Run-Setup install "/RbrDir=`"$rbr`"" "/AcDir=`"$ac`""
    Check ($code -eq 0 -and (Test-Path $dll) -and (Test-Path $acApp) -and (Test-Path $testerTuned)) 'installs into both sims' "exit $code"
    Check ((Get-ItemProperty $key).rbr -eq $rbr -and (Get-ItemProperty $key).'assetto-corsa' -eq $ac) 'remembers their folders' ''

    Add-Content $tuned '; tuned'; Add-Content $testerTuned '; tuned'
    Remove-Item $dll, $acApp
    $code = Run-Setup update
    Check ($code -eq 0 -and (Test-Path $dll) -and (Test-Path $acApp)) 'an update without folders does the same sims' "exit $code"
    Check ((Get-Content $tuned)[-1] -eq '; tuned' -and (Get-Content $testerTuned)[-1] -eq '; tuned') 'and keeps tuned presets' ''

    $code = Run-Setup drop "/AcDir=`"$ac`""
    $volume = Get-Content "$rbr\rallysimfans_personal.ini" | Where-Object { $_ -match '^fmod_mastervolume=' }
    Check ($code -eq 0 -and -not (Test-Path $dll) -and (Test-Path $acApp) -and "$volume" -eq 'fmod_mastervolume=0.8') 'a sim left out is cleaned' "exit $code, $volume"

    $code = Run-Setup wrong "/RbrDir=`"$temp\nowhere`""
    Check ($code -ne 0 -and (Test-Path $acApp)) 'a folder without the game is refused' "exit $code"

    $p = Start-Process "$app\unins000.exe" '/VERYSILENT', '/SUPPRESSMSGBOXES', "/LOG=`"$temp\uninstall.log`"" -Wait -PassThru
    for ($i = 0; $i -lt 40 -and (Test-Path "$app\unins000.exe"); $i++) { Start-Sleep -Milliseconds 250 }   # it deletes itself last
    $left = @(Get-ChildItem $app -Recurse -File -ErrorAction SilentlyContinue | ForEach-Object { $_.FullName.Substring($app.Length) })
    Check ($p.ExitCode -eq 0 -and -not (Test-Path $acApp) -and (Test-Path "$ac\apps\python\Chat") -and -not (Test-Path $key)) 'uninstalls from the sims' "exit $($p.ExitCode)"
    Check ("$left" -eq '\dist\Tester\presets\lancia_stratos_hf.ini') 'only the tuned preset stays in the program folder' "$left"
} finally {
    if ($fail) { Write-Host "Logs kept in $temp" } else { Remove-Item -Recurse -Force $temp }
}
if ($fail) { Write-Host "$fail SETUP TEST(S) FAILED"; exit 1 }
Write-Host 'all setup tests passed'
exit 0
