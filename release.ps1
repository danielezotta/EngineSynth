# Builds what a GitHub release needs, for the version in installer\product.psd1, into dist\Release:
#   EngineSynth-Setup-<version>.exe   the installer, for all supported sims (Inno Setup 6.4 or later)
#   EngineSynth-<version>.zip         the same files without Setup: run install.ps1
#   SHA256SUMS.txt                    checked by update.ps1
# It publishes nothing; the last lines it prints say how.
#   .\release.ps1              # full rebuild and all tests first
#   .\release.ps1 -SkipBuild   # package what is in dist
param([switch]$SkipBuild)
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot

$iscc = "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe", "$env:ProgramFiles\Inno Setup 6\ISCC.exe", "$env:LOCALAPPDATA\Programs\Inno Setup 6\ISCC.exe" |
    Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $iscc) { throw 'Inno Setup 6 not found: https://jrsoftware.org/isdl.php' }
$product = Import-PowerShellDataFile installer\product.psd1
$version = $product.Version
if ($version -notmatch '^\d+\.\d+\.\d+$') { throw "Version $version is not of the form 1.2.3" }

if (-not $SkipBuild) { .\build.ps1 -Full }
$needed = 'dist\RBR\Plugins\EngineSynth.dll', 'dist\AssettoCorsa\apps\python\EngineSynthAC\EngineSynthAC.exe', 'dist\Tester\EngineSoundTester.exe'
foreach ($file in $needed) { if (-not (Test-Path $file)) { throw "$file is missing: a release has every sim" } }

# The package: the tree install.ps1 expects, without sources. From lists, so nothing else lying in dist gets in.
$stage = 'build\release'
Remove-Item $stage -Recurse -Force -ErrorAction SilentlyContinue
New-Item -ItemType Directory -Force "$stage\dist\Tester", dist\Release | Out-Null
Copy-Item LICENSE, install.ps1, update.ps1, installer, presets $stage -Recurse
Remove-Item "$stage\installer\EngineSynth.iss", "$stage\installer\package-readme.txt"
Copy-Item installer\package-readme.txt "$stage\README.txt"
Copy-Item dist\Tester\EngineSoundTester.exe "$stage\dist\Tester"
Copy-Item presets "$stage\dist\Tester" -Recurse
$acPresets = (Select-String src\sims\assetto-corsa\EngineSynthAC.py -Pattern '"(\w+\.ini)"').Matches | ForEach-Object { $_.Groups[1].Value } | Sort-Object -Unique
foreach ($file in @('RBR\Plugins\EngineSynth.dll', 'RBR\Plugins\EngineSynth\EngineSynth.ini') +
        @('EngineSynthAC.exe', 'EngineSynthAC.py' | ForEach-Object { "AssettoCorsa\apps\python\EngineSynthAC\$_" }) +
        @($acPresets | ForEach-Object { "AssettoCorsa\apps\python\EngineSynthAC\presets\$_" }) +
        @('EngineSynthBridge.lua', 'manifest.ini', 'icon.png' | ForEach-Object { "AssettoCorsa\apps\lua\EngineSynthBridge\$_" })) {
    New-Item -ItemType Directory -Force (Split-Path "$stage\dist\$file") | Out-Null
    Copy-Item "dist\$file" "$stage\dist\$file"
}

$setup = "EngineSynth-Setup-$version.exe"
$zip = "EngineSynth-$version.zip"
Compress-Archive "$stage\*" "dist\Release\$zip" -Force
& $iscc /Qp "/DAppVersion=$version" "/DRepository=$($product.Repository)" "/DStage=$PSScriptRoot\$stage" "/DOutput=$PSScriptRoot\dist\Release" installer\EngineSynth.iss
if ($LASTEXITCODE) { throw 'Inno Setup failed' }
$sums = foreach ($file in $setup, $zip) { "$((Get-FileHash "dist\Release\$file" -Algorithm SHA256).Hash.ToLower())  $file" }
[System.IO.File]::WriteAllLines("$PSScriptRoot\dist\Release\SHA256SUMS.txt", $sums)

Write-Host "=== Done: dist\Release ($version)"
Write-Host 'To publish it, commit, then:'
Write-Host "  gh release create v$version dist\Release\$setup dist\Release\$zip dist\Release\SHA256SUMS.txt --title `"Engine Synth $version`" --generate-notes"
