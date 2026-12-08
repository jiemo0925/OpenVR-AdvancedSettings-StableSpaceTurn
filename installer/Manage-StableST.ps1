[CmdletBinding()]
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('Install', 'Restore')]
    [string] $Mode,
    [string] $InstallPath,
    [switch] $Preview
)

$ErrorActionPreference = 'Stop'

function Find-SteamOVRAS {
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
    $paths = foreach ($library in $libraries) {
        if (![IO.Path]::IsPathRooted($library)) { continue }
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
        Assert-Closed

        if ($hasTarget) { [IO.Directory]::Move($target, $displaced) }
        try {
            [IO.Directory]::Move($staging, $target)
        } catch {
            $moveError = $_
            if ($hasTarget) {
                try {
                    [IO.Directory]::Move($displaced, $target)
                } catch {
                    throw "Replacement and rollback failed. The previous installation is at $displaced. $moveError $_"
                }
            }
            throw "Replacement failed. Staged files are at $staging. $moveError"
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
