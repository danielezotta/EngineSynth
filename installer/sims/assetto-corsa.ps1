# Assetto Corsa: the in-game Python app with its audio process, and the CSP Lua bridge. No game file is changed.

@{
    Id        = 'assetto-corsa'
    Name      = 'Assetto Corsa'
    Exe       = 'acs.exe'
    Processes = 'acs', 'EngineSynthAC'
    Package   = 'dist\AssettoCorsa'
    Find      = { Find-SteamGame 'assettocorsa' }
    Install   = {
        param($dir, $package, $presets, $options)
        $app = "$dir\apps\python\EngineSynthAC"
        $bridge = "$dir\apps\lua\EngineSynthBridge"
        New-Item -ItemType Directory -Force $app, $bridge | Out-Null
        Copy-Item "$package\apps\python\EngineSynthAC\EngineSynthAC.*" $app -Force
        Copy-Item "$package\apps\lua\EngineSynthBridge\*" $bridge -Force
        # Only the cars the package has: the app does not drive the others.
        $cars = (Get-ChildItem "$package\apps\python\EngineSynthAC\presets\*.ini").Name
        Install-Presets (Get-ChildItem "$presets\*.ini" | Where-Object { $cars -contains $_.Name }) "$app\presets" -Overwrite:$options.OverwritePresets
        Write-Host "App installed to $app, CSP bridge to $bridge"
        Write-Host 'Enable EngineSynthAC in the game''s Python app settings.'
    }
    Uninstall = {
        param($dir, $presets, $options)
        $app = "$dir\apps\python\EngineSynthAC"
        Uninstall-Presets "$app\presets"
        Remove-Item "$app\EngineSynthAC.*" -ErrorAction SilentlyContinue
        if (Test-Path -LiteralPath "$app\EngineSynthAC.exe") { throw "Could not remove $app\EngineSynthAC.exe" }
        Remove-Item -LiteralPath "$app\__pycache__" -Recurse -Force -ErrorAction SilentlyContinue
        if ((Test-Path -LiteralPath $app) -and -not (Get-ChildItem -LiteralPath $app)) { Remove-Item -LiteralPath $app }
        Remove-Item -LiteralPath "$dir\apps\lua\EngineSynthBridge" -Recurse -Force -ErrorAction SilentlyContinue
        Write-Host "App and CSP bridge removed from $dir\apps"
    }
}
