# install.ps1 against disposable game folders in %TEMP% (never the real games). Richard Burns Rally:
#   - a custom -Port must reach the plugin's own INI too, not only RBR's NGP endpoints;
#   - the endpoint list is compared token by token (127.0.0.1:68880 is not 127.0.0.1:6888);
#   - -Uninstall takes the plugin out and restores each car's stock FMOD volume as it was before the first install.
#   - a fresh install gets the current settings template (ReplayAcoustics=1: physical replay acoustics); an upgrade keeps
#     the installed EngineSynth.ini as it is (no ReplayAcoustics key: the plugin reads the earlier replay profile, 0);
#     a second install changes nothing in it.
#   - an update replaces the presets we installed, keeps those the user tuned (new version as .ini.new), drops those no
#     longer shipped, and backs up the ones of an install from before installed.txt.
# Assetto Corsa: the app, bridge and preset go in, and come out without touching the rest of apps\.
# Run by build.ps1 after the other tests; exits 1 if a check fails.
# The parts are independent (a game folder each) and run at once; -Part runs one.
param([ValidateSet('settings', 'upgrade', 'presets', 'assetto-corsa')][string]$Part)
$ErrorActionPreference = 'Stop'
$root = Split-Path (Split-Path $PSScriptRoot)
if (-not $Part) {
    $jobs = foreach ($p in 'settings', 'upgrade', 'presets', 'assetto-corsa') {
        Start-Job { & powershell -NoProfile -ExecutionPolicy Bypass -File $args[0] -Part $args[1] 2>&1 | ForEach-Object { "$_" }; "exit $LASTEXITCODE" } -ArgumentList $PSCommandPath, $p
    }
    $lines = @($jobs | Wait-Job | Receive-Job)
    $jobs | Remove-Job
    $lines | Where-Object { $_ -notmatch '^exit \d' }
    if (@($lines | Where-Object { $_ -eq 'exit 0' }).Count -ne @($jobs).Count) { Write-Host 'INSTALL TEST(S) FAILED'; exit 1 }
    Write-Host 'all install tests passed'
    exit 0
}
$fail = 0
function Check([bool]$ok, [string]$what, [string]$detail) {
    Write-Host ("{0}  {1}: {2}" -f ($(if ($ok) { 'PASS' } else { 'FAIL' })), $what, $detail)
    if (-not $ok) { $script:fail++ }
}
function IniValue($file, $section, $key) {
    $in = $false
    foreach ($l in [System.IO.File]::ReadAllLines($file)) {
        if ($l -match '^\s*\[(.+)\]\s*$') { $in = $Matches[1] -ieq $section; continue }
        if ($in -and $l -match "^\s*$([regex]::Escape($key))\s*=(.*)$") { return $Matches[1].Trim() }
    }
    return $null
}

if ($Part -eq 'settings') {
    $rbr = Join-Path ([System.IO.Path]::GetTempPath()) ("EngineSynthInstallTest_" + [guid]::NewGuid().ToString('N').Substring(0, 8))
    New-Item -ItemType Directory -Force "$rbr\Plugins" | Out-Null
    try {
        Set-Content "$rbr\RichardBurnsRally_SSE.exe" ''
        Set-Content "$rbr\RichardBurnsRally.ini" "[NGP]`r`nudpTelemetryEndpoints=127.0.0.1:6776,127.0.0.1:68880`r`n"
        # Car 106 (the Fabia) had its own stock volume; the other presets' cars had none.
        Set-Content "$rbr\rallysimfans_personal.ini" "[car106]`r`nfmod_mastervolume=0.8`r`nother=1`r`n"

        $out = & powershell -NoProfile -ExecutionPolicy Bypass -File "$root\install.ps1" -RbrDir $rbr -Port 6888 2>&1 | Out-String
        $installed = $LASTEXITCODE -eq 0
        Check $installed 'install -Port 6888 runs' "exit $LASTEXITCODE"
        if (-not $installed) { Write-Host $out }

        $pluginIni = "$rbr\Plugins\EngineSynth\EngineSynth.ini"
        $port = if (Test-Path $pluginIni) { IniValue $pluginIni 'Settings' 'UdpPort' } else { $null }
        Check ($port -eq '6888') 'the plugin listens on the port RBR sends to' "UdpPort=$port (want 6888)"

        $replay = if (Test-Path $pluginIni) { IniValue $pluginIni 'Settings' 'ReplayAcoustics' } else { $null }
        Check ($replay -eq '1') 'a fresh install selects physical replay acoustics' "ReplayAcoustics=$replay (want 1)"

        $before = (Get-FileHash $pluginIni -Algorithm SHA256).Hash
        $null = & powershell -NoProfile -ExecutionPolicy Bypass -File "$root\install.ps1" -RbrDir $rbr -Port 6888 2>&1 | Out-String
        $after = (Get-FileHash $pluginIni -Algorithm SHA256).Hash
        Check ($LASTEXITCODE -eq 0 -and $before -eq $after) 'a second install leaves the settings as they are' "exit $LASTEXITCODE"

        $eps = @((IniValue "$rbr\RichardBurnsRally.ini" 'NGP' 'udpTelemetryEndpoints') -split ',' | ForEach-Object { $_.Trim() })
        Check ($eps -contains '127.0.0.1:6888' -and $eps -contains '127.0.0.1:68880' -and $eps -contains '127.0.0.1:6776') `
            'endpoints compared whole: 127.0.0.1:68880 does not count as 127.0.0.1:6888' ($eps -join ',')

        $muted = (IniValue "$rbr\rallysimfans_personal.ini" 'car106' 'fmod_mastervolume') -eq '0'
        Check $muted 'stock FMOD muted for car 106' ''
        foreach ($mode in 'Original', 'Muted') {
            & "$root\install.ps1" -RbrDir $rbr -CarId 106 -StockAudio $mode
            $actual = IniValue "$rbr\rallysimfans_personal.ini" 'car106' 'fmod_mastervolume'
            $expected = if ($mode -eq 'Original') { '0.8' } else { '0' }
            Check ($actual -eq $expected -and (IniValue "$rbr\rallysimfans_personal.ini" 'car107' 'fmod_mastervolume') -eq '0' -and
                   (Test-Path "$rbr\Plugins\EngineSynth.dll")) "per-car audio $mode" "volume $actual"
        }

        $out = & powershell -NoProfile -ExecutionPolicy Bypass -File "$root\install.ps1" -RbrDir $rbr -Port 6888 -Uninstall 2>&1 | Out-String
        $removed = $LASTEXITCODE -eq 0
        if (-not $removed) { Write-Host $out }
        $vol106 = IniValue "$rbr\rallysimfans_personal.ini" 'car106' 'fmod_mastervolume'
        $other = IniValue "$rbr\rallysimfans_personal.ini" 'car106' 'other'
        $added = @(Get-ChildItem "$root\presets\*.ini" | ForEach-Object {
            ((Get-Content $_ | Where-Object { $_ -match '^\s*rsfCarIds\s*=' }) -replace '^[^=]*=\s*', '' -replace ';.*', '') -split ',' } |
            ForEach-Object { $_.Trim() } | Where-Object { $_ -and $_ -ne '106' } |
            Where-Object { $null -ne (IniValue "$rbr\rallysimfans_personal.ini" "car$_" 'fmod_mastervolume') })
        $eps = @((IniValue "$rbr\RichardBurnsRally.ini" 'NGP' 'udpTelemetryEndpoints') -split ',' | ForEach-Object { $_.Trim() })
        Check ($removed -and $vol106 -eq '0.8' -and $other -eq '1' -and $added.Count -eq 0 -and -not (Test-Path "$rbr\Plugins\EngineSynth.dll") -and
               -not ($eps -contains '127.0.0.1:6888') -and $eps -contains '127.0.0.1:68880') `
            '-Uninstall restores the stock FMOD volumes, removes the plugin and its endpoint' `
            "exit $LASTEXITCODE, car106 $vol106 (want 0.8), cars given a volume they didn't have: $($added.Count), endpoints $($eps -join ',')"
    } finally {
        Remove-Item -Recurse -Force $rbr
    }
}

if ($Part -eq 'upgrade') {
    # An upgrade: an EngineSynth.ini from before ReplayAcoustics, with a user's own volume.
    $old = Join-Path ([System.IO.Path]::GetTempPath()) ("EngineSynthInstallTest_" + [guid]::NewGuid().ToString('N').Substring(0, 8))
    New-Item -ItemType Directory -Force "$old\Plugins\EngineSynth" | Out-Null
    try {
        Set-Content "$old\RichardBurnsRally_SSE.exe" ''
        Set-Content "$old\RichardBurnsRally.ini" "[NGP]`r`nudpTelemetryEndpoints=127.0.0.1:6776`r`n"
        Set-Content "$old\rallysimfans_personal.ini" "[car102]`r`nother=1`r`n"
        Set-Content "$old\Plugins\EngineSynth\EngineSynth.ini" "[Settings]`r`nEnabled=1`r`nVolume=55`r`nUdpPort=6777`r`n"
        $null = & powershell -NoProfile -ExecutionPolicy Bypass -File "$root\install.ps1" -RbrDir $old 2>&1 | Out-String
        $oldIni = "$old\Plugins\EngineSynth\EngineSynth.ini"
        $vol = IniValue $oldIni 'Settings' 'Volume'
        $ra = IniValue $oldIni 'Settings' 'ReplayAcoustics'
        Check ($LASTEXITCODE -eq 0 -and $vol -eq '55' -and $null -eq $ra) 'an upgrade keeps the installed settings (replay profile as before)' `
            "exit $LASTEXITCODE, Volume=$vol (want 55), ReplayAcoustics=$ra (want none)"
    } finally {
        Remove-Item -Recurse -Force $old
    }
}

if ($Part -eq 'presets') {
    $rbr = Join-Path ([System.IO.Path]::GetTempPath()) ("EngineSynthInstallTest_" + [guid]::NewGuid().ToString('N').Substring(0, 8))
    New-Item -ItemType Directory -Force "$rbr\Plugins" | Out-Null
    try {
        Set-Content "$rbr\RichardBurnsRally_SSE.exe" ''
        Set-Content "$rbr\RichardBurnsRally.ini" "[NGP]`r`nudpTelemetryEndpoints=127.0.0.1:6776`r`n"
        Set-Content "$rbr\rallysimfans_personal.ini" "[car102]`r`nfmod_mastervolume=0.8`r`n"
        # Presets over an update. fab: from before installed.txt; stratos: installed by us, out of date; yaris: tuned by the user.
        $sets = "$rbr\Plugins\EngineSynth\presets"
        function Install { $script:log = & powershell -NoProfile -ExecutionPolicy Bypass -File "$root\install.ps1" -RbrDir $rbr @args 2>&1 | Out-String; $LASTEXITCODE -eq 0 }
        function Same($name) { (Get-FileHash "$sets\$name").Hash -eq (Get-FileHash "$root\presets\$name").Hash }
        New-Item -ItemType Directory -Force $sets | Out-Null
        Set-Content "$sets\skoda_fabia_rs_rally2.ini" '; older'
        $ok = Install
        Check ($ok -and (Same 'skoda_fabia_rs_rally2.ini') -and @(Get-ChildItem "$sets\backup\skoda_fabia_rs_rally2-*.ini").Count -eq 1) `
            'a preset from before installed.txt is backed up, then replaced' ''
        # As if the last install had shipped other versions of these, and one preset more.
        $list = "$sets\installed.txt"
        foreach ($name in 'lancia_stratos_hf.ini', 'toyota_gr_yaris_rally2.ini', 'dropped.ini') { Set-Content "$sets\$name" "; old $name" }
        Add-Content "$sets\dropped.ini" 'rsfCarIds = 102'
        $keep = Get-Content $list | Where-Object { $_ -notmatch '  (lancia_stratos_hf|toyota_gr_yaris_rally2)\.ini$' }
        $keep += foreach ($name in 'lancia_stratos_hf.ini', 'toyota_gr_yaris_rally2.ini', 'dropped.ini') { "$((Get-FileHash "$sets\$name").Hash)  $name" }
        Set-Content $list $keep
        (Get-Content "$rbr\rallysimfans_personal.ini") -replace '^fmod_mastervolume=0\.8$', 'fmod_mastervolume=0' | Set-Content "$rbr\rallysimfans_personal.ini"
        Set-Content "$sets\toyota_gr_yaris_rally2.ini" '; tuned'
        Set-Content "$sets\mine.ini" '; my own car'
        $ok = Install
        Check ($ok -and (Same 'lancia_stratos_hf.ini') -and -not (Test-Path "$sets\dropped.ini") -and (Test-Path "$sets\mine.ini")) `
            'an update replaces our presets, drops the retired one, leaves the user''s own' ''
        $vol = IniValue "$rbr\rallysimfans_personal.ini" 'car102' 'fmod_mastervolume'
        $fabia = IniValue "$rbr\rallysimfans_personal.ini" 'car106' 'fmod_mastervolume'
        Check ($vol -eq '0.8' -and $fabia -eq '0') 'the retired preset''s car gets its stock sound back' "car102 $vol (want 0.8), car106 $fabia (want 0)"
        Check ((Get-Content "$sets\toyota_gr_yaris_rally2.ini") -eq '; tuned' -and (Same 'toyota_gr_yaris_rally2.ini') -eq $false -and
               (Get-FileHash "$sets\toyota_gr_yaris_rally2.ini.new").Hash -eq (Get-FileHash "$root\presets\toyota_gr_yaris_rally2.ini").Hash) `
            'a tuned preset is kept, the new version next to it' ''
        $ok = Install -OverwritePresets
        Check ($ok -and (Same 'toyota_gr_yaris_rally2.ini') -and -not (Test-Path "$sets\toyota_gr_yaris_rally2.ini.new")) '-OverwritePresets replaces it' ''
        $ok = Install -Uninstall
        Check ($ok -and -not (Test-Path "$sets\lancia_stratos_hf.ini") -and (Test-Path "$sets\mine.ini")) 'uninstalling leaves the user''s own preset' ''
    } finally {
        Remove-Item -Recurse -Force $rbr
    }
}

if ($Part -eq 'assetto-corsa') {
    $ac = Join-Path ([System.IO.Path]::GetTempPath()) ("EngineSynthInstallTest_" + [guid]::NewGuid().ToString('N').Substring(0, 8))
    New-Item -ItemType Directory -Force "$ac\apps\python\Chat" | Out-Null
    try {
        Set-Content "$ac\acs.exe" ''
        $null = & powershell -NoProfile -ExecutionPolicy Bypass -File "$root\install.ps1" -AcDir $ac 2>&1 | Out-String
        $app = "$ac\apps\python\EngineSynthAC"
        $files = "$app\EngineSynthAC.exe", "$app\EngineSynthAC.py", "$app\presets\lancia_037.ini", "$app\presets\lancia_stratos_hf.ini", "$ac\apps\lua\EngineSynthBridge\EngineSynthBridge.lua"
        $missing = @($files | Where-Object { -not (Test-Path $_) })
        Check ($LASTEXITCODE -eq 0 -and -not $missing) 'Assetto Corsa: app, preset and bridge installed' "exit $LASTEXITCODE, missing: $missing"
        # Every car the app names has its preset installed, and the CSP bridge names the same cars.
        $map = [regex]::Matches((Get-Content "$app\EngineSynthAC.py" -Raw), '(?m)^    "([^"]+)": "(\w+\.ini)"')
        $py = @($map | ForEach-Object { $_.Groups[1].Value } | Sort-Object)
        $lua = @([regex]::Matches((Get-Content "$ac\apps\lua\EngineSynthBridge\EngineSynthBridge.lua" -Raw), "(?m)^  (?:\['([^']+)'\]|(\w+)) = true,") |
            ForEach-Object { $_.Groups[1].Value + $_.Groups[2].Value } | Sort-Object)
        # CSP lists a window only under [WINDOW_...], and its script must have the function it names.
        $manifest = Get-Content "$ac\apps\lua\EngineSynthBridge\manifest.ini" -Raw
        $main = [regex]::Match($manifest, '(?s)\[WINDOW_\.\.\.\].*?FUNCTION_MAIN = (\w+)').Groups[1].Value
        $icon = [regex]::Match($manifest, 'ICON = (\S+)').Groups[1].Value
        Check ($main -and $icon -and (Test-Path "$ac\apps\lua\EngineSynthBridge\$icon") -and (Get-Content "$ac\apps\lua\EngineSynthBridge\EngineSynthBridge.lua" -Raw).Contains("function script.$main(")) 'Assetto Corsa: the equalizer window is one CSP lists' "$main, $icon"
        # The page the two sides share: the same version of its name.
        $names = @(Get-Content "$root\src\sims\assetto-corsa\CspTelemetry.h", "$ac\apps\lua\EngineSynthBridge\EngineSynthBridge.lua" | Select-String 'EngineSynthAC_CSP_v\d+' -AllMatches | ForEach-Object { $_.Matches.Value } | Sort-Object -Unique)
        Check ($names.Count -eq 1) 'Assetto Corsa: app and bridge share the same page' "$names"
        $missing = @($map | ForEach-Object { $_.Groups[2].Value } | Where-Object { -not (Test-Path "$app\presets\$_") })
        Check ($py.Count -gt 1 -and ($py -join '|') -eq ($lua -join '|') -and -not $missing) 'Assetto Corsa: app and bridge name the same cars, each with its preset' "$($py.Count) and $($lua.Count) cars, missing: $missing"
        $null = & powershell -NoProfile -ExecutionPolicy Bypass -File "$root\install.ps1" -AcDir $ac -Uninstall 2>&1 | Out-String
        Check ($LASTEXITCODE -eq 0 -and -not (Test-Path $app) -and -not (Test-Path "$ac\apps\lua\EngineSynthBridge") -and (Test-Path "$ac\apps\python\Chat")) `
            'Assetto Corsa: uninstalled, other apps left' "exit $LASTEXITCODE"
    } finally {
        Remove-Item -Recurse -Force $ac
    }
}

if ($fail) { Write-Host "$fail failed in $Part"; exit 1 }
exit 0
