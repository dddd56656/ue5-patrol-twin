# Shallow-clone verified upstream UE5 plugins into Plugins/ (not committed to git).
# Usage:
#   powershell -ExecutionPolicy Bypass -File scripts/bootstrap_upstreams.ps1
#   powershell -ExecutionPolicy Bypass -File scripts/bootstrap_upstreams.ps1 -IncludeColosseum -IncludeCesium

[CmdletBinding()]
param(
    [switch]$IncludeRclUE = $true,
    [switch]$IncludeColosseum = $false,
    [switch]$IncludeCesium = $false,
    [switch]$DryRun = $false
)

$ErrorActionPreference = "Stop"
$RepoRoot = Resolve-Path (Join-Path $PSScriptRoot "..")
$PluginsDir = Join-Path $RepoRoot "Plugins"

function Clone-Upstream {
    param(
        [string]$Name,
        [string]$Url,
        [string]$TargetDir,
        [string]$Note
    )
    Write-Host "==> [$Name] $Url" -ForegroundColor Cyan
    Write-Host "    Target: $TargetDir"
    Write-Host "    Note:   $Note"
    if (Test-Path $TargetDir) {
        Write-Host "    [skip] Already exists." -ForegroundColor Yellow
        return
    }
    if ($DryRun) {
        Write-Host "    [dry-run] Would run: git clone --depth 1 --recurse-submodules --shallow-submodules $Url $TargetDir"
        return
    }
    git clone --depth 1 --recurse-submodules --shallow-submodules $Url $TargetDir
    if ($LASTEXITCODE -ne 0) {
        throw "git clone failed for $Name ($Url)"
    }
    $Commit = git -C $TargetDir rev-parse HEAD
    Write-Host "    [ok] Cloned HEAD=$Commit (pin this SHA in your release branch!)" -ForegroundColor Green
}

if (-not (Test-Path $PluginsDir)) {
    New-Item -ItemType Directory -Path $PluginsDir | Out-Null
}

if ($IncludeRclUE) {
    Clone-Upstream `
        -Name "rclUE" `
        -Url "https://github.com/rapyuta-robotics/rclUE.git" `
        -TargetDir (Join-Path $PluginsDir "rclUE") `
        -Note "Select branch/tag matching your UE5.4/5.5 + ROS 2 Humble/Jazzy distro; enable rclUE in PatrolTwinUE5.uproject after build."
}

if ($IncludeColosseum) {
    Clone-Upstream `
        -Name "Colosseum" `
        -Url "https://github.com/codexlabsllc/Colosseum.git" `
        -TargetDir (Join-Path $PluginsDir "Colosseum") `
        -Note "Run Colosseum build.cmd, then copy or symlink Unreal/Plugins/AirSim into Plugins/AirSim and enable AirSim in PatrolTwinUE5.uproject."
}

if ($IncludeCesium) {
    Clone-Upstream `
        -Name "cesium-unreal" `
        -Url "https://github.com/CesiumGS/cesium-unreal.git" `
        -TargetDir (Join-Path $PluginsDir "CesiumForUnreal") `
        -Note "Prefer official Cesium for Unreal prebuilt release for UE5.4/5.5 when available, or build cesium-native with CMake."
}

Write-Host "`nDone. Next: regenerate UE5 project files and build PatrolTwinUE5Editor (see HANDOFF.md)." -ForegroundColor Green
