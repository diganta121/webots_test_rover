<#
.SYNOPSIS
  Activate the ROS 2 (RoboStack / pixi) environment in THIS PowerShell session. No registry, no permanent PATH change.

.DESCRIPTION
  Dot-source it:   . .\scripts\ros2.ps1
  Then `ros2`, `rviz2`, `python -m ros_bridge.node` ... work in this window only. Close the window and everything is gone.
  Where things live is set by variables (override them before dot-sourcing, or pass parameters):
    $PixiDir     folder with pixi.exe              default C:\Users\dutta\tools\pixi
    $RosEnvDir   folder with pixi.toml (the env)   default C:\Users\dutta\projects\ros2_win
    $DomainId    ROS_DOMAIN_ID (isolates DDS)      default 42 (0..101; same value on every machine that should talk)
  Details and removal: ROS_SETUP.md
#>
param(
    [string]$PixiDir = $(if ($env:CATERPILLAR_PIXI_DIR) { $env:CATERPILLAR_PIXI_DIR } else { Join-Path $env:USERPROFILE 'tools\pixi' }),
    [string]$RosEnvDir = $(if ($env:CATERPILLAR_ROS_ENV_DIR) { $env:CATERPILLAR_ROS_ENV_DIR } else { Join-Path $env:USERPROFILE 'projects\ros2_win' }),
    [int]$DomainId = $(if ($env:ROS_DOMAIN_ID) { [int]$env:ROS_DOMAIN_ID } else { 42 })
)

$pixi = Join-Path $PixiDir 'pixi.exe'
if (-not (Test-Path $pixi)) { Write-Error "pixi.exe not found in $PixiDir (see ROS_SETUP.md, step 1)"; return }
if (-not (Test-Path (Join-Path $RosEnvDir 'pixi.toml'))) { Write-Error "no pixi.toml in $RosEnvDir (see ROS_SETUP.md, step 2)"; return }

$env:Path = "$PixiDir;$env:Path"                       # this session only
$hook = & $pixi shell-hook --shell powershell --manifest-path (Join-Path $RosEnvDir 'pixi.toml') | Out-String
$prevEap = $ErrorActionPreference; $ErrorActionPreference = 'SilentlyContinue'   # the hook reports the missing local_setup.ps1 (handled below)
Invoke-Expression $hook 2>$null                         # sets PATH, CONDA_PREFIX, AMENT_PREFIX_PATH, ... for this session
$ErrorActionPreference = $prevEap

# RoboStack's PowerShell hook calls Library\local_setup.ps1, which does not exist in the Windows packages (only local_setup.bat does), so
# the per-package settings (the rviz_ogre_vendor bin folder on PATH, ...) are missing and rviz2.exe dies with 0xC0000135 (OgreMain.dll not found).
# Run the .bat in cmd and copy the variables it changed into this session.
$setup = Join-Path $env:CONDA_PREFIX 'Library\local_setup.bat'
if (Test-Path $setup) {
    $lines = & cmd.exe /d /c "call `"$setup`" >nul 2>&1 & set"
    foreach ($line in $lines) {
        $i = $line.IndexOf('=')
        if ($i -lt 1) { continue }
        $name = $line.Substring(0, $i); $value = $line.Substring($i + 1)
        if ($name -match '^(=|_ament_|ament_python)' ) { continue }
        if ((Get-Item -Path "Env:$name" -ErrorAction SilentlyContinue).Value -ne $value) { Set-Item -Path "Env:$name" -Value $value }
    }
}
$env:ROS_DOMAIN_ID = "$DomainId"
Write-Host "ROS 2 environment active (ROS_DOMAIN_ID=$DomainId, prefix $env:CONDA_PREFIX)"
