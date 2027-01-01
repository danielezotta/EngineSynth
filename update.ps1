# Updates an installation made by Setup.exe: looks up the newest release on GitHub and, if you agree, downloads its
# Setup, checks it against the release's SHA256SUMS.txt and runs it. Setup then updates the program and the simulators
# chosen before. Nothing is checked or sent unless you start this ("Check for updates" in the Start menu).
#   .\update.ps1          # asks in a window
#   .\update.ps1 -Check   # only prints whether there is a newer version
param([switch]$Check, [string]$Api)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'   # Invoke-WebRequest is many times slower with its progress bar
[Net.ServicePointManager]::SecurityProtocol = [Net.ServicePointManager]::SecurityProtocol -bor [Net.SecurityProtocolType]::Tls12

function Show([string]$text, [string]$buttons = 'OK', [string]$icon = 'Information') {
    if ($Check) { Write-Host $text; return }
    Add-Type -AssemblyName System.Windows.Forms
    [System.Windows.Forms.MessageBox]::Show($text, 'Engine Synth', $buttons, $icon)
}

$temp = $null
try {
    $product = Import-PowerShellDataFile (Join-Path $PSScriptRoot 'installer\product.psd1')
    if (-not $Api) { $Api = "https://api.github.com/repos/$($product.Repository)/releases/latest" }
    try { $release = Invoke-RestMethod $Api -Headers @{ 'User-Agent' = 'EngineSynth-updater' } }
    catch {
        if ($_.Exception.Response -and [int]$_.Exception.Response.StatusCode -eq 404) { $null = Show 'No release has been published yet.'; exit 0 }
        throw
    }
    $latest = [version]($release.tag_name -replace '^v', '')
    if ($latest -le [version]$product.Version) { $null = Show "Engine Synth $($product.Version) is up to date."; exit 0 }
    if ($Check) { Show "Engine Synth $latest is available (installed: $($product.Version))."; exit 0 }
    $answer = Show "Engine Synth $latest is available (installed: $($product.Version)).`n`nClose your simulators, then choose Yes to download and install it." 'YesNo' 'Question'
    if ($answer -ne 'Yes') { exit 0 }

    $name = "EngineSynth-Setup-$latest.exe"
    $temp = Join-Path ([System.IO.Path]::GetTempPath()) ('EngineSynth-' + [guid]::NewGuid().ToString('N'))
    New-Item -ItemType Directory $temp | Out-Null
    foreach ($file in $name, 'SHA256SUMS.txt') {
        $asset = $release.assets | Where-Object { $_.name -eq $file }
        if (-not $asset) { throw "Release $latest has no $file." }
        Invoke-WebRequest $asset.browser_download_url -OutFile (Join-Path $temp $file) -UseBasicParsing -Headers @{ 'User-Agent' = 'EngineSynth-updater' }
    }
    $line = Get-Content (Join-Path $temp 'SHA256SUMS.txt') | Where-Object { $_ -match "^[0-9a-f]{64}  $([regex]::Escape($name))$" }
    if (-not $line -or $line.Substring(0, 64) -ne (Get-FileHash (Join-Path $temp $name) -Algorithm SHA256).Hash) { throw "The download of $name is damaged. Try again." }

    $setup = Start-Process (Join-Path $temp $name) '/SILENT /SP-' -Wait -PassThru
    if ($setup.ExitCode -eq 0) { $null = Show "Engine Synth $latest is installed." }
    else { throw "Setup did not finish (exit code $($setup.ExitCode)). Run it again from $($release.html_url)" }
} catch {
    $null = Show "Update failed: $_" 'OK' 'Error'
    exit 1
} finally {
    if ($temp) { Remove-Item -LiteralPath $temp -Recurse -Force -ErrorAction SilentlyContinue }
}
