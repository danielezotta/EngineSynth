# Richard Burns Rally with RallySimFans (RSF) and its NGP physics.
#   1. Plugins\EngineSynth.dll and Plugins\EngineSynth\ (settings, presets). An existing EngineSynth.ini is kept.
#   2. RichardBurnsRally.ini [NGP]: udpTelemetry=1 and endpoint 127.0.0.1:<port> added (6776 kept for SimHub etc.).
#      The plugin listens on the same port (its EngineSynth.ini, Settings/UdpPort): -Port, else the one it has, else 6777.
#   3. rallysimfans_personal.ini: fmod_mastervolume=0 for every car that has a preset (mutes the stock engine sound).
# Both game inis are backed up as *.enginesynth.bak by the first install; uninstalling restores the volumes from there.

# Files and settings of the game in $dir.
function Get-RbrState($dir, $port) {
    $s = @{
        PluginDir = "$dir\Plugins\EngineSynth"
        PluginIni = "$dir\Plugins\EngineSynth\EngineSynth.ini"
        GameIni   = "$dir\RichardBurnsRally.ini"
        Personal  = "$dir\rallysimfans_personal.ini"
        Port      = $port
    }
    if (-not $s.Port) {
        $s.Port = 6777
        $have = Get-IniValue $s.PluginIni 'Settings' 'UdpPort'
        if ($have -match '^\d+$') { $s.Port = [int]$have }
    }
    $s.Endpoint = "127.0.0.1:$($s.Port)"
    $s.Endpoints = @(((Get-IniValue $s.GameIni 'NGP' 'udpTelemetryEndpoints') -split ',') | ForEach-Object { $_.Trim() } | Where-Object { $_ })
    return $s
}

# RSF car ids the presets replace.
function Get-RbrCars([string[]]$folders) {
    $seen = @{}
    foreach ($f in Get-ChildItem ($folders | ForEach-Object { "$_\*.ini" }) -ErrorAction SilentlyContinue) {
        $ids = (Get-Content -LiteralPath $f.FullName | Where-Object { $_ -match '^\s*rsfCarIds\s*=' }) -replace '^[^=]*=\s*', '' -replace ';.*', ''
        foreach ($id in ($ids -split ',' | ForEach-Object { $_.Trim() } | Where-Object { $_ })) {
            if (-not $seen[$id]) { $seen[$id] = $true; [pscustomobject]@{ Id = $id; Preset = $f.Name } }
        }
    }
}

# Mutes the stock engine sound of these cars, or gives them the volume they had before the first install.
function Set-RbrCarVolumes($personal, [string[]]$ids, [switch]$Restore) {
    $values = [ordered]@{}
    foreach ($id in $ids) { $values["car$id"] = if ($Restore) { Get-IniValue "$personal.enginesynth.bak" "car$id" 'fmod_mastervolume' } else { '0' } }
    Set-IniValues $personal 'fmod_mastervolume' $values
}

function Install-Rbr($dir, $package, $presets, $port, $overwrite) {
    $s = Get-RbrState $dir $port
    foreach ($file in $s.GameIni, $s.Personal) {
        if (-not (Test-Path -LiteralPath $file)) { throw "$file not found. Engine Synth needs the RallySimFans version of Richard Burns Rally, started at least once." }
    }
    New-Item -ItemType Directory -Force $s.PluginDir | Out-Null
    $before = @(Get-RbrCars "$($s.PluginDir)\presets").Id
    Copy-Item "$package\Plugins\EngineSynth.dll" "$dir\Plugins\" -Force
    Install-Presets (Get-ChildItem "$presets\*.ini") "$($s.PluginDir)\presets" -Overwrite:$overwrite
    if (-not (Test-Path -LiteralPath $s.PluginIni)) { Copy-Item "$package\Plugins\EngineSynth\EngineSynth.ini" $s.PluginDir }
    Set-IniValue $s.PluginIni 'Settings' 'UdpPort' $s.Port
    Write-Host "Plugin installed to $dir\Plugins, listening on UDP port $($s.Port)"

    Backup $s.GameIni
    $endpoints = $s.Endpoints
    if ($endpoints -notcontains $s.Endpoint) { $endpoints += $s.Endpoint }
    Set-IniValue $s.GameIni 'NGP' 'udpTelemetry' '1'
    Set-IniValue $s.GameIni 'NGP' 'udpTelemetryEndpoints' ($endpoints -join ',')
    Write-Host "NGP UDP telemetry enabled, endpoints: $($endpoints -join ',')"

    Backup $s.Personal
    $cars = @(Get-RbrCars $presets)
    Set-RbrCarVolumes $s.Personal $cars.Id
    # Cars that had a preset until this update get their own sound back.
    $now = @(Get-RbrCars "$($s.PluginDir)\presets").Id
    $dropped = @($before | Where-Object { $_ -and $now -notcontains $_ })
    if ($dropped) { Set-RbrCarVolumes $s.Personal $dropped -Restore; Write-Host "Stock engine sound restored for $($dropped.Count) cars without a preset now" }
    Write-Host "Stock engine sound muted for $($cars.Count) cars"
    Write-Host 'In the game: Options > Plugins > Engine Synth shows the live status.'
}

function Uninstall-Rbr($dir, $presets, $port) {
    $s = Get-RbrState $dir $port
    # The cars of the installed presets too: they may come from another version.
    $cars = @(Get-RbrCars $presets, "$($s.PluginDir)\presets")
    Remove-Item -LiteralPath "$dir\Plugins\EngineSynth.dll" -ErrorAction SilentlyContinue
    if (Test-Path -LiteralPath "$dir\Plugins\EngineSynth.dll") { throw "Could not remove $dir\Plugins\EngineSynth.dll" }
    Uninstall-Presets "$($s.PluginDir)\presets"
    Write-Host "Plugin removed from $dir\Plugins (your settings stay in $($s.PluginDir))"
    if ($s.Endpoints -contains $s.Endpoint) {
        Set-IniValue $s.GameIni 'NGP' 'udpTelemetryEndpoints' (($s.Endpoints | Where-Object { $_ -ne $s.Endpoint }) -join ',')
        Write-Host "NGP endpoint $($s.Endpoint) removed"
    }
    if (-not (Test-Path -LiteralPath "$($s.Personal).enginesynth.bak")) { Write-Warning "no $($s.Personal).enginesynth.bak: stock volumes left as they are" }
    else {
        Set-RbrCarVolumes $s.Personal $cars.Id -Restore
        Write-Host "Stock engine sound restored for $($cars.Count) cars"
    }
}

# One car's stock sound back on, or muted again, for comparing it with the synth.
function Set-RbrStockAudio($dir, $presets, $carId, $mode) {
    $personal = "$dir\rallysimfans_personal.ini"
    if (@(Get-RbrCars $presets).Id -notcontains "$carId") { throw "No preset for RSF car $carId" }
    if (-not (Test-Path -LiteralPath "$personal.enginesynth.bak")) { throw "Missing original-volume backup: $personal.enginesynth.bak" }
    Set-RbrCarVolumes $personal "$carId" -Restore:($mode -eq 'Original')
    Write-Host "Stock audio for RSF car $carId set to $mode"
}

@{
    Id        = 'rbr'
    Name      = 'Richard Burns Rally'
    Exe       = 'RichardBurnsRally_SSE.exe'
    Processes = 'RichardBurnsRally_SSE'
    Package   = 'dist\RBR'
    Find      = { Get-RegistryValue 'HKLM:\SOFTWARE\WOW6432Node\Rallysimfans RBR' 'InstallPath'; Find-OnDrives 'RichardBurnsRally_SSE.exe' 'RichardBurnsRally.ini' }
    Install   = { param($dir, $package, $presets, $options) Install-Rbr $dir $package $presets $options.Port $options.OverwritePresets }
    Uninstall = { param($dir, $presets, $options) Uninstall-Rbr $dir $presets $options.Port }
}
