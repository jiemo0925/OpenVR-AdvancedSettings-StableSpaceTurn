[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('Install', 'Restore')]
    [string] $Mode,
    [string] $InstallPath,
    [switch] $Preview
)

$ErrorActionPreference = 'Stop'

function Get-SteamLibraries {
    $registryKeys = @(
        @{ Path = 'HKCU:\Software\Valve\Steam'; Name = 'SteamPath' },
        @{ Path = 'HKLM:\SOFTWARE\WOW6432Node\Valve\Steam'; Name = 'InstallPath' },
        @{ Path = 'HKLM:\SOFTWARE\Valve\Steam'; Name = 'InstallPath' }
    )
    $steamRoots = foreach ($entry in $registryKeys) {
        $value = Get-ItemProperty -LiteralPath $entry.Path -Name $entry.Name -ErrorAction SilentlyContinue
        if ($value) { $value.($entry.Name) }
    }
    $libraries = foreach ($steamRoot in $steamRoots) {
        $steamRoot
        $vdf = Join-Path $steamRoot 'steamapps\libraryfolders.vdf'
        if (Test-Path -LiteralPath $vdf -PathType Leaf) {
            foreach ($match in [regex]::Matches((Get-Content -Raw -Encoding UTF8 -LiteralPath $vdf), '(?m)^\s*"path"\s+"([^"]+)"')) {
                $match.Groups[1].Value.Replace('\\', '\')
            }
        }
    }
    return @($libraries | Where-Object { $_ -and [IO.Path]::IsPathRooted($_) } | Sort-Object -Unique)
}

function Find-SteamOVRAS {
    $libraries = Get-SteamLibraries
    $paths = foreach ($library in $libraries) {
        $manifest = Join-Path $library 'steamapps\appmanifest_1009850.acf'
        if (!(Test-Path -LiteralPath $manifest -PathType Leaf)) { continue }
        $match = [regex]::Match((Get-Content -Raw -Encoding UTF8 -LiteralPath $manifest), '(?m)^\s*"installdir"\s+"([^"\\/]+)"')
        if ($match.Success -and $match.Groups[1].Value -notin '.', '..') {
            $candidate = Join-Path $library ('steamapps\common\' + $match.Groups[1].Value)
            $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($candidate)
        }
    }
    $uniquePaths = @($paths | Sort-Object -Unique)
    if ($uniquePaths.Count -ne 1) {
        throw "Expected one Steam OVR Advanced Settings installation. Found $($uniquePaths.Count). Use -InstallPath with the folder containing AdvancedSettings.exe. $($uniquePaths -join ', ')"
    }
    return $uniquePaths[0]
}

function Get-OpenVRPathsFile {
    return Join-Path $env:LOCALAPPDATA 'openvr\openvrpaths.vrpath'
}

function Find-VRPathReg {
    $candidates = New-Object System.Collections.Generic.List[string]
    $vrpaths = Get-OpenVRPathsFile
    if (Test-Path -LiteralPath $vrpaths -PathType Leaf) {
        try {
            $json = Get-Content -Raw -Encoding UTF8 -LiteralPath $vrpaths | ConvertFrom-Json
            foreach ($rt in @($json.runtime)) {
                if ($rt) { $candidates.Add((Join-Path $rt 'bin\win64\vrpathreg.exe')) }
            }
        } catch {}
    }
    foreach ($library in (Get-SteamLibraries)) {
        $candidates.Add((Join-Path $library 'steamapps\common\SteamVR\bin\win64\vrpathreg.exe'))
    }
    foreach ($c in $candidates) {
        if ($c -and (Test-Path -LiteralPath $c -PathType Leaf)) {
            return $c
        }
    }
    return $null
}

function Get-RegisteredStableSTDrivers {
    $vrpathsFile = Get-OpenVRPathsFile
    if (!(Test-Path -LiteralPath $vrpathsFile -PathType Leaf)) {
        return @()
    }
    $json = Get-Content -Raw -Encoding UTF8 -LiteralPath $vrpathsFile | ConvertFrom-Json
    return @($json.external_drivers | Where-Object { $_ -and ($_ -match '(?i)[\\/]stablest_ankle[\\/]?$') })
}

function Assert-StableSTDriverPayload([string] $Folder) {
    $requiredDriverFiles = @(
        'drivers\stablest_ankle\driver.vrdrivermanifest',
        'drivers\stablest_ankle\bin\win64\driver_stablest_ankle.dll',
        'drivers\stablest_ankle\resources\settings\default.vrsettings'
    )
    foreach ($rel in $requiredDriverFiles) {
        $full = Join-Path $Folder $rel
        if (!(Test-Path -LiteralPath $full -PathType Leaf)) {
            throw "Missing required companion driver file '$rel' in $Folder"
        }
    }
}

function Invoke-VRPathReg([string] $ExePath, [string[]] $Arguments) {
    $oldEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        $output = & $ExePath @Arguments 2>&1
        return @{ ExitCode = $LASTEXITCODE; Output = ($output -join ' ') }
    } finally {
        $ErrorActionPreference = $oldEap
    }
}

function Set-StableSTDriverRegistration([string] $DriverDir, [string] $Action) {
    $vrpathreg = Find-VRPathReg
    $vrpathsFile = Get-OpenVRPathsFile
    $existingMatches = @(Get-RegisteredStableSTDrivers)

    if ($Action -eq 'Add') {
        $manifestFile = Join-Path $DriverDir 'driver.vrdrivermanifest'
        if (!$DriverDir -or !(Test-Path -LiteralPath $manifestFile -PathType Leaf)) {
            throw "Cannot register companion driver; missing manifest at: $manifestFile"
        }
    }

    if ($vrpathreg) {
        foreach ($oldPath in $existingMatches) {
            $res = Invoke-VRPathReg $vrpathreg @('removedriver', $oldPath)
            if ($res.ExitCode -ne 0) {
                throw "Failed to unregister SteamVR driver via vrpathreg (exit code $($res.ExitCode)): $oldPath. $($res.Output)"
            }
        }
        if ($Action -eq 'Add') {
            $res = Invoke-VRPathReg $vrpathreg @('adddriver', $DriverDir)
            if ($res.ExitCode -ne 0) {
                throw "Failed to register SteamVR driver via vrpathreg (exit code $($res.ExitCode)): $DriverDir. $($res.Output)"
            }
            if (Test-Path -LiteralPath $vrpathsFile -PathType Leaf) {
                $afterAdd = @(Get-RegisteredStableSTDrivers)
                $normTarget = $DriverDir.TrimEnd('\', '/')
                $matched = @($afterAdd | Where-Object { $_.TrimEnd('\', '/').Equals($normTarget, [StringComparison]::OrdinalIgnoreCase) })
                if ($matched.Count -eq 0) {
                    throw "vrpathreg adddriver returned 0, but '$DriverDir' was not found in $vrpathsFile"
                }
            }
            Write-Host "SteamVR driver registered: $DriverDir"
        } else {
            if (Test-Path -LiteralPath $vrpathsFile -PathType Leaf) {
                $remaining = @(Get-RegisteredStableSTDrivers)
                if ($remaining.Count -gt 0) {
                    throw "SteamVR driver entry still present after removedriver in ${vrpathsFile}: $($remaining -join ', ')"
                }
            }
            if ($existingMatches.Count -gt 0) {
                Write-Host "SteamVR driver unregistered: $($existingMatches -join ', ')"
            }
        }
        return
    }

    # Fallback: update openvrpaths.vrpath directly if vrpathreg.exe was not found
    if (!(Test-Path -LiteralPath $vrpathsFile -PathType Leaf)) {
        if ($Action -eq 'Add') {
            throw "Neither vrpathreg.exe nor $vrpathsFile was found; cannot register companion SteamVR driver."
        }
        return
    }

    $json = Get-Content -Raw -Encoding UTF8 -LiteralPath $vrpathsFile | ConvertFrom-Json
    $kept = @($json.external_drivers | Where-Object { $_ -and -not ($_ -match '(?i)[\\/]stablest_ankle[\\/]?$') })
    if ($Action -eq 'Add') {
        $kept += $DriverDir
        Write-Host "SteamVR driver registered (openvrpaths.vrpath): $DriverDir"
    } elseif ($existingMatches.Count -gt 0) {
        Write-Host "SteamVR driver unregistered (openvrpaths.vrpath): $($existingMatches -join ', ')"
    }
    $json.external_drivers = @($kept)
    $json | ConvertTo-Json -Depth 10 | Set-Content -LiteralPath $vrpathsFile -Encoding UTF8
}

function Get-NormalizedDriverSet([string[]] $Paths) {
    $norm = foreach ($p in @($Paths)) {
        if ($p) { $p.TrimEnd('\', '/').ToLowerInvariant() }
    }
    return @($norm | Sort-Object -Unique)
}

function Compare-DriverSet([string[]] $Expected, [string[]] $Actual) {
    $e = @(Get-NormalizedDriverSet $Expected)
    $a = @(Get-NormalizedDriverSet $Actual)
    if ($e.Count -ne $a.Count) { return $false }
    for ($i = 0; $i -lt $e.Count; $i++) {
        if ($e[$i] -ne $a[$i]) { return $false }
    }
    return $true
}

function Restore-PreviousDriverRegistrations([string[]] $PreviousPaths) {
    $vrpathreg = Find-VRPathReg
    $vrpathsFile = Get-OpenVRPathsFile
    $errors = New-Object System.Collections.Generic.List[string]

    if (Test-Path -LiteralPath $vrpathsFile -PathType Leaf) {
        $alreadyMatches = @(Get-RegisteredStableSTDrivers)
        if (Compare-DriverSet -Expected $PreviousPaths -Actual $alreadyMatches) {
            return
        }
    }

    if ($vrpathreg) {
        $current = @(Get-RegisteredStableSTDrivers)
        foreach ($p in $current) {
            $res = Invoke-VRPathReg $vrpathreg @('removedriver', $p)
            if ($res.ExitCode -ne 0) {
                $errors.Add("removedriver failed (exit $($res.ExitCode)) for '$p': $($res.Output)")
            }
        }
        foreach ($p in @($PreviousPaths)) {
            if (!$p) { continue }
            $manifest = Join-Path $p 'driver.vrdrivermanifest'
            if (!(Test-Path -LiteralPath $manifest -PathType Leaf)) {
                $errors.Add("cannot re-register '$p': missing driver.vrdrivermanifest")
                continue
            }
            $res = Invoke-VRPathReg $vrpathreg @('adddriver', $p)
            if ($res.ExitCode -ne 0) {
                $errors.Add("adddriver failed (exit $($res.ExitCode)) for '$p': $($res.Output)")
            }
        }
    } elseif (Test-Path -LiteralPath $vrpathsFile -PathType Leaf) {
        $json = Get-Content -Raw -Encoding UTF8 -LiteralPath $vrpathsFile | ConvertFrom-Json
        $kept = @($json.external_drivers | Where-Object { $_ -and -not ($_ -match '(?i)[\\/]stablest_ankle[\\/]?$') })
        foreach ($p in @($PreviousPaths)) {
            if ($p) { $kept += $p }
        }
        $json.external_drivers = @($kept)
        $json | ConvertTo-Json -Depth 10 | Set-Content -LiteralPath $vrpathsFile -Encoding UTF8
    } elseif (@($PreviousPaths).Count -gt 0) {
        $errors.Add("neither vrpathreg.exe nor $vrpathsFile found to restore previous registrations")
    }

    if (Test-Path -LiteralPath $vrpathsFile -PathType Leaf) {
        $actualAfter = @(Get-RegisteredStableSTDrivers)
        if (!(Compare-DriverSet -Expected $PreviousPaths -Actual $actualAfter)) {
            $expStr = if (@($PreviousPaths).Count -gt 0) { $PreviousPaths -join ', ' } else { '<none>' }
            $actStr = if ($actualAfter.Count -gt 0) { $actualAfter -join ', ' } else { '<none>' }
            $errors.Add("registration mismatch after rollback (expected: [$expStr], actual: [$actStr])")
        }
    }

    if ($errors.Count -gt 0) {
        throw ($errors -join '; ')
    }
}

function Get-OVRASVariant([string] $Folder) {
    $directory = Get-Item -LiteralPath $Folder -Force
    if (!$directory.PSIsContainer -or ($directory.Attributes -band [IO.FileAttributes]::ReparsePoint)) {
        throw "Expected a regular application directory: $Folder"
    }
    foreach ($file in @('AdvancedSettings.exe', 'action_manifest.json', 'manifest.vrmanifest',
                        'openvr_api.dll')) {
        if (!(Test-Path -LiteralPath (Join-Path $Folder $file) -PathType Leaf)) {
            throw "Missing $file in $Folder"
        }
    }
    if (Test-Path -LiteralPath (Join-Path $Folder 'Qt6Core.dll') -PathType Leaf) {
        $runtimeFiles = @('Qt6Qml.dll', 'Qt6Quick.dll')
        $platformPlugin = @('platforms\qwindows.dll', 'plugins\platforms\qwindows.dll') |
            Where-Object { Test-Path -LiteralPath (Join-Path $Folder $_) -PathType Leaf }
        if (!$platformPlugin) { throw "Missing Qt 6 Windows platform plugin in $Folder" }
    } else {
        $runtimeFiles = @('Qt5Core.dll', 'qtdata\plugins\platforms\qwindows.dll',
                          'res\qml\common\mainwidget.qml')
    }
    foreach ($file in $runtimeFiles) {
        if (!(Test-Path -LiteralPath (Join-Path $Folder $file) -PathType Leaf)) {
            throw "Missing $file in $Folder"
        }
    }
    $manifest = Get-Content -Raw -Encoding UTF8 -LiteralPath (Join-Path $Folder 'manifest.vrmanifest') | ConvertFrom-Json
    if (!($manifest.applications | Where-Object {
        $_.app_key -eq 'steam.overlay.1009850' -and $_.binary_path_windows -eq 'AdvancedSettings.exe'
    })) {
        throw "This folder does not contain the OVR Advanced Settings application: $Folder"
    }
    $actions = (Get-Content -Raw -Encoding UTF8 -LiteralPath (Join-Path $Folder 'action_manifest.json') | ConvertFrom-Json).actions.name
    $description = (Get-Item -LiteralPath (Join-Path $Folder 'AdvancedSettings.exe')).VersionInfo.FileDescription
    if ($description -match 'stableST' -or ($actions -match '/(StableTurn|OneClickTurn)(Left|Right)$')) {
        return 'stableST'
    }
    return 'original'
}

function Assert-Closed {
    $running = @(Get-Process -Name steam, vrmonitor, vrserver, vrcompositor, AdvancedSettings -ErrorAction SilentlyContinue)
    if ($running.Count) {
        throw "Exit OVR Advanced Settings, SteamVR and Steam, then run this again. Still running: $($running.ProcessName -join ', ')"
    }
}

try {
    if (!$InstallPath) { $InstallPath = Find-SteamOVRAS }
    $target = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($InstallPath).TrimEnd('\', '/')
    $parent = Split-Path -Parent $target
    if (!$parent -or !(Test-Path -LiteralPath $parent -PathType Container)) {
        throw "The parent directory of the OVRAS installation does not exist: $target"
    }
    $backup = "$target.stableST-backup"
    $legacyBackup = "$target.steam-backup"
    $payload = Join-Path $PSScriptRoot 'OVR_AdvancedSettings'

    if ($Mode -eq 'Install') {
        if ($target.Equals($payload, [StringComparison]::OrdinalIgnoreCase) -or
            $payload.StartsWith($target + '\', [StringComparison]::OrdinalIgnoreCase) -or
            $target.StartsWith($payload + '\', [StringComparison]::OrdinalIgnoreCase)) {
            throw 'Extract the package outside the installed OVRAS directory.'
        }
        if ((Get-OVRASVariant $payload) -ne 'stableST') { throw "Invalid stableST payload: $payload" }
        Assert-StableSTDriverPayload $payload
    }

    $lock = $null
    try {
        if (!$Preview) {
            $lock = [IO.FileStream]::new("$target.stableST.lock", [IO.FileMode]::OpenOrCreate,
                [IO.FileAccess]::ReadWrite, [IO.FileShare]::None, 1, [IO.FileOptions]::DeleteOnClose)
        }
        $hasBackup = (Test-Path -LiteralPath $backup) -or (Test-Path -LiteralPath $legacyBackup)
        if (!(Test-Path -LiteralPath $backup) -and (Test-Path -LiteralPath $legacyBackup)) {
            $backup = $legacyBackup
        }
        if ($hasBackup -and (Get-OVRASVariant $backup) -ne 'original') {
            throw "The backup contains a stableST build. Select an installation with an original backup: $backup"
        }
        $hasTarget = Test-Path -LiteralPath $target
        $variant = if ($hasTarget) { Get-OVRASVariant $target }
        if (!$hasBackup -and ($Mode -eq 'Restore' -or $variant -ne 'original')) {
            throw 'No original backup found. If stableST is installed, first restore the official files through Steam, then run Install-StableST again.'
        }

        Write-Host "OVRAS directory: $target"
        Write-Host "Original backup: $backup"
        $driverDir = Join-Path $target 'drivers\stablest_ankle'
        Write-Host "Ankle driver   : $driverDir"
        if ($Preview) { return }
        Assert-Closed

        $id = [guid]::NewGuid().ToString('N')
        $staging = "$target.stableST-staging-$id"
        $displaced = if ($hasBackup) { "$target.stableST-previous-$id" } else { $backup }
        $source = if ($Mode -eq 'Install') { $payload } else { $backup }
        $expected = if ($Mode -eq 'Install') { 'stableST' } else { 'original' }

        & robocopy.exe $source $staging /E /COPY:DAT /DCOPY:DAT /R:1 /W:1 /XJ /SL /NP /NFL /NDL /NJH /NJS
        if ($LASTEXITCODE -ge 8 -or (Get-OVRASVariant $staging) -ne $expected) {
            throw "Copy failed. The installed directory was not moved. Staging directory: $staging"
        }
        if ($Mode -eq 'Install') {
            Assert-StableSTDriverPayload $staging
        }
        Assert-Closed

        $previousDriverPaths = @(Get-RegisteredStableSTDrivers)
        $movedTargetOut = $false
        $movedStagingIn = $false

        try {
            if ($hasTarget) {
                [IO.Directory]::Move($target, $displaced)
                $movedTargetOut = $true
            }
            [IO.Directory]::Move($staging, $target)
            $movedStagingIn = $true

            if ($Mode -eq 'Install') {
                Set-StableSTDriverRegistration -DriverDir $driverDir -Action 'Add'
            } else {
                Set-StableSTDriverRegistration -DriverDir $driverDir -Action 'Remove'
            }
        } catch {
            $opError = $_
            $rollbackIssues = New-Object System.Collections.Generic.List[string]
            if ($movedStagingIn) {
                try {
                    [IO.Directory]::Move($target, $staging)
                } catch {
                    $rollbackIssues.Add("Could not move new target back to staging ($staging): $_")
                }
            }
            if ($movedTargetOut) {
                try {
                    [IO.Directory]::Move($displaced, $target)
                } catch {
                    $rollbackIssues.Add("Could not restore previous installation from $displaced to ${target}: $_")
                }
            }
            try {
                Restore-PreviousDriverRegistrations -PreviousPaths $previousDriverPaths
            } catch {
                $rollbackIssues.Add("Could not restore previous driver registrations: $_")
            }

            if ($rollbackIssues.Count -gt 0) {
                $curReg = @()
                try { $curReg = @(Get-RegisteredStableSTDrivers) } catch {}
                $curRegStr = if ($curReg.Count -gt 0) { $curReg -join ', ' } else { '<none>' }
                throw "Operation ($Mode) failed AND rollback was incomplete. Error: $opError | Rollback issues: $($rollbackIssues -join '; ') | Target: $target | Displaced: $displaced | Backup: $backup | Staging: $staging | RegisteredDrivers: [$curRegStr]"
            }
            throw "Operation ($Mode) failed and was cleanly rolled back to previous state. Error: $opError"
        }

        Write-Host "Completed: $Mode"
        if ($hasTarget -and $hasBackup) { Write-Host "Previous installation preserved at: $displaced" }
    } finally {
        if ($lock) { $lock.Dispose() }
    }
} catch {
    Write-Error -Message $_.Exception.Message -ErrorAction Continue
    exit 1
}
