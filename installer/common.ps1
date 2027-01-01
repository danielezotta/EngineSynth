# Shared by install.ps1 and the sims in installer\sims. Windows PowerShell 5.1.

# ---- Ini editing that keeps everything else byte for byte (ISO-8859-1 round-trips any encoding).
$latin1 = [System.Text.Encoding]::GetEncoding(28591)
function Read-Ini($file) { , [System.Collections.Generic.List[string]]([System.IO.File]::ReadAllLines($file, $latin1)) }   # ',': as the list, not unrolled
function Write-Ini($file, $lines) { [System.IO.File]::WriteAllLines($file, [string[]]$lines, $latin1) }
# Line index of key inside [section] (-1: none), and where the section ends (-1: no section; Count: at the end).
function Find-IniKey($lines, $section, $key) {
    $inSec = $false; $found = -1; $end = -1
    for ($i = 0; $i -lt $lines.Count; $i++) {
        if ($lines[$i] -match '^\s*\[(.+)\]\s*$') {
            if ($inSec) { $end = $i; break }
            $inSec = $Matches[1] -ieq $section
            if ($inSec) { $end = $lines.Count }
            continue
        }
        if ($inSec -and $found -lt 0 -and $lines[$i] -match "^\s*$([regex]::Escape($key))\s*=") { $found = $i }
    }
    return $found, $end
}
function Get-IniValue($file, $section, $key) {
    if (-not (Test-Path -LiteralPath $file)) { return $null }
    $lines = Read-Ini $file
    $i, $end = Find-IniKey $lines $section $key
    if ($i -lt 0) { return $null }
    return ($lines[$i] -replace '^[^=]*=', '').Trim()
}
# Sets the same key in several sections, one value each ($null: the key goes), in one write.
function Set-IniValues($file, $key, $values) {
    $lines = Read-Ini $file
    foreach ($section in $values.Keys) {
        $i, $end = Find-IniKey $lines $section $key
        $value = $values[$section]
        if ($null -eq $value) { if ($i -ge 0) { $lines.RemoveAt($i) } }
        elseif ($i -ge 0) { $lines[$i] = "$key=$value" }
        elseif ($end -ge 0) { $lines.Insert($end, "$key=$value") }
        else { $lines.Add("[$section]"); $lines.Add("$key=$value") }
    }
    Write-Ini $file $lines
}
function Set-IniValue($file, $section, $key, $value) { Set-IniValues $file $key @{ $section = $value } }

# ---- Files
# The first install's copy of a game file we change; later runs leave it alone.
function Backup($file) { if (-not (Test-Path -LiteralPath "$file.enginesynth.bak")) { Copy-Item -LiteralPath $file "$file.enginesynth.bak" } }

function Assert-Writable($dir) {
    $probe = Join-Path $dir ("enginesynth-" + [guid]::NewGuid().ToString('N') + '.tmp')
    try { [System.IO.File]::WriteAllText($probe, ''); Remove-Item -LiteralPath $probe }
    catch { throw "Cannot write to $dir. Run this again as administrator." }
}

function Assert-Closed([string[]]$processes, $name) {
    if (Get-Process $processes -ErrorAction SilentlyContinue) { throw "Close $name first." }
}

# ---- Car presets. installed.txt keeps the hash of each preset as we installed it, so a preset the user has tuned is
# told apart from one that is only out of date.
function Get-Hash($file) { (Get-FileHash -LiteralPath $file -Algorithm SHA256).Hash }

function Read-PresetList($dir) {
    $list = @{}
    $file = Join-Path $dir 'installed.txt'
    if (Test-Path -LiteralPath $file) {
        foreach ($line in [System.IO.File]::ReadAllLines($file)) { if ($line -match '^([0-9A-F]{64})  (.+)$') { $list[$Matches[2]] = $Matches[1] } }
    }
    return $list
}

# Updates the presets in $to. A preset tuned by the user stays and the new version goes next to it as <name>.ini.new
# (-Overwrite: replaced). Files from before installed.txt that differ are copied to backup\ first. Presets we installed
# earlier and no longer ship go, unless they were tuned.
function Install-Presets([System.IO.FileInfo[]]$presets, $to, [switch]$Overwrite) {
    New-Item -ItemType Directory -Force $to | Out-Null
    $before = Read-PresetList $to
    $now = @{}
    foreach ($src in $presets) {
        $dst = Join-Path $to $src.Name
        $new = Get-Hash $src.FullName
        $now[$src.Name] = $new
        if (Test-Path -LiteralPath $dst) {
            $have = Get-Hash $dst
            if ($have -ne $new -and -not $Overwrite) {
                $known = $before[$src.Name]
                if ($known -and $have -ne $known) {
                    if ($known -ne $new) {
                        Copy-Item -LiteralPath $src.FullName "$dst.new" -Force
                        Write-Host "Kept your edited $($src.Name); the new version is $($src.Name).new"
                    }
                    continue
                }
                if (-not $known) {
                    $backup = Join-Path $to 'backup'
                    New-Item -ItemType Directory -Force $backup | Out-Null
                    $stamp = (Get-Item -LiteralPath $dst).LastWriteTime.ToString('yyyyMMdd-HHmmss')
                    Copy-Item -LiteralPath $dst (Join-Path $backup "$($src.BaseName)-$stamp.ini") -Force
                }
            }
        }
        Copy-Item -LiteralPath $src.FullName $dst -Force
        Remove-Item -LiteralPath "$dst.new" -ErrorAction SilentlyContinue
    }
    foreach ($name in $before.Keys) {
        $old = Join-Path $to $name
        if ($now[$name] -or -not (Test-Path -LiteralPath $old)) { continue }
        if ((Get-Hash $old) -eq $before[$name]) { Remove-Item -LiteralPath $old; Write-Host "Removed $name (no longer shipped)" }
    }
    # Earlier versions shipped impulse sounds in ir\; nothing reads them now.
    foreach ($name in 'minimal_muffling_01.wav', 'minimal_muffling_02.wav', 'README.txt', 'LICENSE-engine-sim.txt') { Remove-Item -LiteralPath (Join-Path $to "ir\$name") -ErrorAction SilentlyContinue }
    if ((Test-Path -LiteralPath "$to\ir") -and -not (Get-ChildItem -LiteralPath "$to\ir")) { Remove-Item -LiteralPath "$to\ir" }
    [System.IO.File]::WriteAllLines((Join-Path $to 'installed.txt'), [string[]]@($now.Keys | Sort-Object | ForEach-Object { "$($now[$_])  $_" }))
}

# Takes out the presets we installed; tuned ones, .new files and backups stay.
function Uninstall-Presets($dir) {
    if (-not (Test-Path -LiteralPath $dir)) { return }
    $list = Read-PresetList $dir
    foreach ($name in $list.Keys) {
        $file = Join-Path $dir $name
        if ((Test-Path -LiteralPath $file) -and (Get-Hash $file) -eq $list[$name]) { Remove-Item -LiteralPath $file }
        Remove-Item -LiteralPath "$file.new" -ErrorAction SilentlyContinue
    }
    Remove-Item -LiteralPath (Join-Path $dir 'installed.txt') -ErrorAction SilentlyContinue
    if (-not (Get-ChildItem $dir -Recurse -File)) { Remove-Item -LiteralPath $dir -Recurse -Force }
}

# ---- Finding games
function Get-RegistryValue($key, $name) {
    try { return (Get-ItemProperty -Path $key -Name $name -ErrorAction Stop).$name } catch { return $null }
}

# Folders holding $exe at most two levels down on a local drive (C:\Game, C:\Games\Game), the last used first: the one
# whose $recent file (one the game writes) is the newest.
function Find-OnDrives($exe, $recent) {
    $roots = [System.IO.DriveInfo]::GetDrives() | Where-Object { $_.DriveType -eq 'Fixed' -and $_.IsReady } | ForEach-Object { $_.RootDirectory.FullName }
    $found = foreach ($root in $roots) {
        Get-ChildItem "$root*\$exe", "$root*\*\$exe" -File -ErrorAction SilentlyContinue | ForEach-Object { $_.DirectoryName }
    }
    $found | Sort-Object -Descending { $f = Get-Item -LiteralPath (Join-Path $_ $recent) -ErrorAction SilentlyContinue; if ($f) { $f.LastWriteTimeUtc } else { [datetime]::MinValue } }
}

# Folder of a Steam game, from every Steam library.
function Find-SteamGame($folder) {
    $steam = Get-RegistryValue 'HKCU:\Software\Valve\Steam' 'SteamPath'
    if (-not $steam) { $steam = Get-RegistryValue 'HKLM:\SOFTWARE\WOW6432Node\Valve\Steam' 'InstallPath' }
    if (-not $steam) { return }
    $libraries = @($steam)
    $vdf = Join-Path $steam 'steamapps\libraryfolders.vdf'
    if (Test-Path -LiteralPath $vdf) {
        foreach ($line in [System.IO.File]::ReadAllLines($vdf)) { if ($line -match '^\s*"path"\s+"(.+)"') { $libraries += $Matches[1] -replace '\\\\', '\' } }
    }
    foreach ($l in $libraries) { [System.IO.Path]::GetFullPath("$l\steamapps\common\$folder") }
}
