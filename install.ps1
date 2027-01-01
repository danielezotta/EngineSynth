# Installs Engine Synth into the supported sims, or takes it out. Setup.exe runs this script too, so both do the same.
# Each sim is one file in installer\sims, which also says what it changes in the game.
#   .\install.ps1                                 # every supported sim found on this PC
#   .\install.ps1 -Sim assetto-corsa              # one of them
#   .\install.ps1 -RbrDir "C:\Richard Burns Rally"    # Richard Burns Rally in that folder [-Port 6888]
#   .\install.ps1 -AcDir "C:\Program Files (x86)\Steam\steamapps\common\assettocorsa"    # Assetto Corsa in that folder
#   .\install.ps1 -Detect                         # only list the sims found, as id=folder
#   .\install.ps1 -Uninstall [-Sim ..] [-RbrDir ..] [-AcDir ..]
# A preset you have tuned in the game folder is kept on an update; -OverwritePresets replaces it.
#   .\install.ps1 -RbrDir "C:\Richard Burns Rally" -CarId 106 -StockAudio Original|Muted    # RBR: one car's stock sound, for an A/B
param(
    [ValidateSet('rbr', 'assetto-corsa')][string[]]$Sim,
    [string]$RbrDir,
    [string]$AcDir,
    [int]$Port = 0,
    [switch]$Uninstall,
    [switch]$Detect,
    [switch]$OverwritePresets,
    [switch]$Tester,   # only the presets beside the tester (Setup.exe: they can be tuned too)
    [ValidateSet('Original', 'Muted')][string]$StockAudio,
    [int]$CarId
)
$ErrorActionPreference = 'Stop'
trap { Write-Host "ERROR: $_"; exit 1 }
Set-Location $PSScriptRoot
. .\installer\common.ps1

$given = @{ 'rbr' = $RbrDir; 'assetto-corsa' = $AcDir }
$sims = @(foreach ($f in Get-ChildItem installer\sims\*.ps1) { . $f.FullName })
function Find-Sim($s) {
    & $s.Find | Where-Object { $_ -and (Test-Path -LiteralPath (Join-Path $_ $s.Exe)) } | Select-Object -First 1
}

if ($Detect) {
    foreach ($s in $sims) { $dir = Find-Sim $s; if ($dir) { "$($s.Id)=$dir" } }
    return
}

$presets = Join-Path $PSScriptRoot 'presets'
if ($Tester) {
    $to = Join-Path $PSScriptRoot 'dist\Tester\presets'
    if ($Uninstall) { Uninstall-Presets $to }
    else { Install-Presets (Get-ChildItem "$presets\*.ini") $to -Overwrite:$OverwritePresets }
    return
}

# The sims to work on: those named, else those with a folder given, else all found.
$named = if ($Sim) { $Sim } else { @($given.Keys | Where-Object { $given[$_] }) }
$targets = @(foreach ($s in $sims) {
    if ($named -and $named -notcontains $s.Id) { continue }
    $dir = $given[$s.Id]
    if (-not $dir) { $dir = Find-Sim $s }
    if ($dir) { $dir = $dir.TrimEnd('\') }
    if ($dir -and (Test-Path -LiteralPath (Join-Path $dir $s.Exe))) { [pscustomobject]@{ Sim = $s; Dir = $dir } }
    elseif ($named) { throw "$($s.Name) not found$(if ($dir) { " in $dir" }). Give its folder with -RbrDir or -AcDir." }
})
if (-not $targets) { throw 'No supported sim found. Give its folder with -RbrDir or -AcDir.' }

if ($StockAudio -or $PSBoundParameters.ContainsKey('CarId')) {
    if (-not $StockAudio -or -not $PSBoundParameters.ContainsKey('CarId') -or $Uninstall -or $PSBoundParameters.ContainsKey('Port')) {
        throw 'Use -StockAudio Original|Muted with -CarId, separately from installation or removal.'
    }
    $rbr = $targets | Where-Object { $_.Sim.Id -eq 'rbr' }
    if (-not $rbr) { throw '-StockAudio is for Richard Burns Rally.' }
    Assert-Closed $rbr.Sim.Processes $rbr.Sim.Name
    Set-RbrStockAudio $rbr.Dir $presets $CarId $StockAudio
    return
}

# Everything that can be refused is checked before the first file changes.
foreach ($t in $targets) {
    Assert-Closed $t.Sim.Processes $t.Sim.Name
    Assert-Writable $t.Dir
    if (-not $Uninstall -and -not (Test-Path $t.Sim.Package)) { throw "$($t.Sim.Package) not found. Run build.ps1 first." }
}

$options = @{ Port = $Port; OverwritePresets = [bool]$OverwritePresets }
foreach ($t in $targets) {
    Write-Host "=== $($t.Sim.Name): $($t.Dir)"
    if ($Uninstall) { & $t.Sim.Uninstall $t.Dir $presets $options }
    else { & $t.Sim.Install $t.Dir (Join-Path $PSScriptRoot $t.Sim.Package) $presets $options }
}
Write-Host 'Done.'
