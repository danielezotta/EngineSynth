# Builds the tester (32-bit) and the package of each supported sim, with Visual Studio (2019 or later) that has the
# C++ x86/x64 build tools. Sets the compiler environment directly (vcvarsall breaks on some PATH entries).
#
# dist\RBR and dist\AssettoCorsa mirror the game folders: install.ps1 copies them in.
#
# Compiles only the targets whose sources changed (any file in their source folders, or this script) and runs the
# tests only if their exes changed or the last run didn't pass, so a preset change just copies files.
#   .\build.ps1                     # what changed
#   .\build.ps1 -NoTests            # same, tests compiled but not run
#   .\build.ps1 -Full               # everything, and the stress tests at full length (before a commit; after deleting a source)
#   .\build.ps1 -Sim assetto-corsa  # that sim's package only: no tester, no tests
# The RBR plugin needs SDK headers that are not in the repository (docs/building.md); without them it is skipped.
param([switch]$Full, [switch]$NoTests, [ValidateSet('rbr', 'assetto-corsa')][string[]]$Sim)
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot

# True if $target is missing or older than any file in $inputs (this script always counts).
function Stale([string]$target, [string[]]$inputs) {
    if ($Full -or -not (Test-Path $target)) { return $true }
    $built = (Get-Item $target).LastWriteTimeUtc
    foreach ($f in @(Get-ChildItem $inputs -Recurse -File) + (Get-Item $PSCommandPath)) {
        if ($f.LastWriteTimeUtc -gt $built) { return $true }
    }
    return $false
}

$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vsInstall = if (Test-Path $vswhere) { & $vswhere -latest -products * -version '[16.0,' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath }
if (-not $vsInstall) { throw 'Visual Studio 2019 or later with the C++ x86/x64 build tools not found.' }
$vsRoot = "$vsInstall\VC\Tools\MSVC"
$msvc = (Get-ChildItem $vsRoot | Sort-Object Name | Select-Object -Last 1).FullName
$sdk = 'C:\Program Files (x86)\Windows Kits\10'
$sdkVer = (Get-ChildItem "$sdk\Include" | Sort-Object Name | Select-Object -Last 1).Name

$path = $env:PATH
$env:INCLUDE = "$msvc\include;$sdk\Include\$sdkVer\ucrt;$sdk\Include\$sdkVer\um;$sdk\Include\$sdkVer\shared"
function Use-Arch([string]$arch) {   # x86 or x64
    $env:PATH = "$msvc\bin\Hostx64\$arch;$sdk\bin\$sdkVer\x64;$path"
    $env:LIB = "$msvc\lib\$arch;$sdk\Lib\$sdkVer\ucrt\$arch;$sdk\Lib\$sdkVer\um\$arch"
}

$shared = 'src\core\Preset.cpp', 'src\core\AudioOut.cpp', 'src\core\Camera.cpp'
$synth = 'src\synth\Engine.cpp', 'src\synth\Network.cpp', 'src\synth\Cylinder.cpp', 'src\synth\Turbo.cpp', 'src\synth\Supercharger.cpp'
$flags = '/nologo', '/O2', '/EHsc', '/std:c++17', '/MT', '/W3', '/MP', '/D_CRT_SECURE_NO_WARNINGS'

$plugin = $shared + 'src\core\CarLibrary.cpp', 'src\sims\rbr\NgpTelemetry.cpp'   # the RBR plugin and the tester (its live mode)

# The car presets, into a package.
function Copy-Presets([string]$to, [string]$filter = '*.ini') {
    New-Item -ItemType Directory -Force $to | Out-Null
    Copy-Item "presets\$filter" $to -Force
}

# ---- Richard Burns Rally: a 32-bit plugin DLL
function Build-Rbr {
    foreach ($header in 'IPlugin.h', 'IRBRGame.h') {
        if (Test-Path "ext\rbrsdk\$header") { continue }
        $missing = "Missing ext\rbrsdk\$header (docs/building.md)"
        if ($Sim) { throw $missing }
        Write-Warning "$missing. RBR plugin skipped."
        return
    }
    $dll = 'dist\RBR\Plugins\EngineSynth.dll'
    New-Item -ItemType Directory -Force build\rbr, dist\RBR\Plugins\EngineSynth | Out-Null
    if (Stale $dll src\core, src\synth, src\sims\rbr, ext\rbrsdk) {
        Write-Host '=== RBR plugin'
        Use-Arch x86
        & cl.exe @flags /Iext\rbrsdk /LD /Fobuild\rbr\ src\sims\rbr\Plugin.cpp @plugin @synth /Fe:$dll /link /DEF:src\sims\rbr\EngineSynth.def /MANIFEST:EMBED user32.lib comctl32.lib shell32.lib gdi32.lib
        if ($LASTEXITCODE) { throw 'RBR plugin build failed' }
        Remove-Item dist\RBR\Plugins\EngineSynth.lib, dist\RBR\Plugins\EngineSynth.exp -ErrorAction SilentlyContinue
    } else { Write-Host '=== RBR plugin: up to date' }
    Copy-Presets dist\RBR\Plugins\EngineSynth\presets
    # The settings template, always the current one: a fresh install takes it, an update keeps the user's own.
    Copy-Item src\sims\rbr\EngineSynth.ini dist\RBR\Plugins\EngineSynth\ -Force
}

# ---- Assetto Corsa: the in-game Python app, its 64-bit audio process and the CSP bridge
function Build-AssettoCorsa {
    $app = 'dist\AssettoCorsa\apps\python\EngineSynthAC'
    $bridge = 'dist\AssettoCorsa\apps\lua\EngineSynthBridge'
    New-Item -ItemType Directory -Force build\assetto-corsa, $app, $bridge | Out-Null
    if (Stale "$app\EngineSynthAC.exe" src\core, src\synth, src\sims\assetto-corsa) {
        Write-Host '=== Assetto Corsa companion'
        Use-Arch x64
        & cl.exe @flags /Fobuild\assetto-corsa\ src\sims\assetto-corsa\Companion.cpp @shared @synth /Fe:$app\EngineSynthAC.exe
        if ($LASTEXITCODE) { throw 'Assetto Corsa companion build failed' }
    } else { Write-Host '=== Assetto Corsa companion: up to date' }
    Copy-Item src\sims\assetto-corsa\EngineSynthAC.py $app -Force
    # Only the cars the app drives: CARS in EngineSynthAC.py.
    foreach ($preset in (Select-String src\sims\assetto-corsa\EngineSynthAC.py -Pattern '"(\w+\.ini)"').Matches | ForEach-Object { $_.Groups[1].Value } | Sort-Object -Unique) { Copy-Presets "$app\presets" $preset }
    Copy-Item src\sims\assetto-corsa\csp\EngineSynthBridge.lua, src\sims\assetto-corsa\csp\manifest.ini, src\sims\assetto-corsa\csp\icon.png $bridge -Force
}

if (-not $Sim -or $Sim -contains 'rbr') { Build-Rbr }
if (-not $Sim -or $Sim -contains 'assetto-corsa') { Build-AssettoCorsa }
if ($Sim) { Write-Host "=== Done: $($Sim -join ', ')"; return }

# ---- Tester and tests
Use-Arch x86
New-Item -ItemType Directory -Force build\tester, dist\Tester | Out-Null
if (Stale dist\Tester\EngineSoundTester.exe src\core, src\synth, src\tester, src\sims\rbr) {
    Write-Host '=== Tester'
    & rc.exe /nologo /fo build\tester\Tester.res src\tester\Tester.rc
    if ($LASTEXITCODE) { throw 'tester icon build failed' }
    & cl.exe @flags /DUNICODE /D_UNICODE /Fobuild\tester\ src\tester\Tester.cpp build\tester\Tester.res @plugin @synth /Fe:dist\Tester\EngineSoundTester.exe /link /SUBSYSTEM:WINDOWS user32.lib gdi32.lib
    if ($LASTEXITCODE) { throw 'tester build failed' }
} else { Write-Host '=== Tester: up to date' }
Copy-Presets dist\Tester\presets

New-Item -ItemType Directory -Force build\test, dist\Test | Out-Null
$passed = 'build\test\passed.stamp'   # written after a run that passed; -Full runs don't reuse it
# Each test exe is checked on its own (a deleted one is rebuilt), and the stamp only counts if it is newer than all of them.
$tests = 'dist\Test\AcousticsTest.exe', 'dist\Test\SynthTest.exe', 'dist\Test\AudioTest.exe', 'dist\Test\CameraTest.exe'
$staleTests = $false
foreach ($t in $tests) { if (Stale $t src\core, src\synth, src\test, src\tester, src\sims, installer, install.ps1) { $staleTests = $true } }
if ((Test-Path $passed) -and -not $staleTests) {
    $stamp = (Get-Item $passed).LastWriteTimeUtc
    if (@($tests | Where-Object { (Get-Item $_).LastWriteTimeUtc -gt $stamp }).Count) { Remove-Item $passed }
}
if ($staleTests) {
    Write-Host '=== Compiling tests'
    Remove-Item $passed -ErrorAction SilentlyContinue
    & cl.exe @flags /Fobuild\test\ src\test\AcousticsTest.cpp /Fe:dist\Test\AcousticsTest.exe
    if ($LASTEXITCODE) { throw 'AcousticsTest build failed' }
    & cl.exe @flags /Fobuild\test\ src\test\SynthTest.cpp @synth src\core\Preset.cpp src\core\Camera.cpp /Fe:dist\Test\SynthTest.exe
    if ($LASTEXITCODE) { throw 'SynthTest build failed' }
    & cl.exe @flags /Fobuild\test\ src\test\AudioTest.cpp src\core\AudioOut.cpp /Fe:dist\Test\AudioTest.exe
    if ($LASTEXITCODE) { throw 'AudioTest build failed' }
    & cl.exe @flags /Fobuild\test\ src\test\CameraTest.cpp src\core\Camera.cpp /Fe:dist\Test\CameraTest.exe
    if ($LASTEXITCODE) { throw 'CameraTest build failed' }
}

if ($NoTests) {
    Write-Host '=== Tests: not run (-NoTests)'
} elseif (-not $Full -and (Test-Path $passed)) {
    Write-Host '=== Tests: unchanged since they last passed'
} else {
    Write-Host '=== Tests'
    & dist\Test\AcousticsTest.exe
    if ($LASTEXITCODE) { throw 'AcousticsTest failed' }
    if ($Full) { & dist\Test\SynthTest.exe --full } else { & dist\Test\SynthTest.exe }
    if ($LASTEXITCODE) { throw 'SynthTest failed' }
    & dist\Test\AudioTest.exe
    if ($LASTEXITCODE) { throw 'AudioTest failed' }
    & dist\Test\CameraTest.exe
    if ($LASTEXITCODE) { throw 'CameraTest failed' }
    & powershell -NoProfile -ExecutionPolicy Bypass -File src\test\InstallTest.ps1
    if ($LASTEXITCODE) { throw 'InstallTest failed' }
    Set-Content $passed ''
}
Write-Host '=== Done: dist'
