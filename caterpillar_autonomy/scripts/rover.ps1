<#
.SYNOPSIS
  The one entry point for the ROS side of the Caterpillar stack on Windows (Windows PowerShell 5.1). The ROS nodes run in WSL (distro cac-jazzy);
  the hardware host (io_server.py, or the Webots controller in io-server mode) runs on Windows, next to the COM ports and Webots.

.DESCRIPTION
  Commands
    check            Windows Python modules, the Webots executable, then `rover.sh check` in WSL
    setup            `rover.sh fix-opencv` in WSL (a newer OpenCV for the stack, no sudo)
    setup-yolo       install optional Ultralytics YOLO into an isolated WSL environment for brain_node
    build            `colcon build` of ros2_ws, in WSL
    up <Mode>        start the hardware host (unless Mode is webots or monitor), then the ROS nodes in the foreground
    status           the ROS run processes in WSL and the PIDs this script recorded
    down             stop the hardware host and Webots (stop file, then taskkill), then `rover.sh down` in WSL

  Modes
    sim              io_server.py --source sim (kinematic simulator), ROS nodes with source:=sim
    hw               io_server.py --source hw (the REAL rover: wheels up, power cut-off in reach), ROS nodes with source:=hw
    webots           Webots world with the controller in io-server mode (CATERPILLAR_IO_SERVER=1), ROS nodes with source:=webots
    monitor          no robot: RViz and the operator window only

  Options: -FloorMap record|steer (with -Nav explorer, this ONE run only: the floor map only records, or steers = the default; UNVERIFIED on the rover), -Nav native|nav2|explorer, -World NAME (webots: the world, default lunar_arena), -NoRviz, -NoGui, -Stage N (passed to the hardware host and the bringup), -MaxPwm N (bench: cap every PWM of the
  Windows hardware host), -Distro cac-jazzy, -Headless (webots: no 3D view).

.EXAMPLE
  .\scripts\rover.ps1 check
  .\scripts\rover.ps1 up sim
  .\scripts\rover.ps1 up hw -Stage 5 -MaxPwm 51
  .\scripts\rover.ps1 up webots -Headless -Nav nav2
  .\scripts\rover.ps1 down

  Run it from the caterpillar_autonomy folder or from anywhere (it finds the stack from its own location).
  Ctrl+C in the window stops the ROS nodes (rover.sh traps it) and the finally block stops the hardware host.
#>
param(
    [Parameter(Position = 0)] [ValidateSet('check', 'setup', 'setup-yolo', 'build', 'up', 'status', 'down', 'webots-start', 'webots-stop')] [string]$Command = 'check',
    [Parameter(Position = 1)] [ValidateSet('sim', 'webots', 'hw', 'monitor')] [string]$Mode = 'sim',
    [ValidateSet('native', 'nav2', 'explorer')] [string]$Nav = 'explorer',
    [string]$World = 'lunar_arena',
    [switch]$NoRviz,
    [switch]$NoGui,
    [int]$Stage = -1,
    [int]$MaxPwm = 0,
    [string]$Distro = 'cac-jazzy',
    [switch]$Headless,
    [string]$Ai = '',
    [switch]$NoDashboard,
    [string]$FloorMap = ''
)

$Stack = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$RunDir = Join-Path $Stack 'logs\ros_run'
$StopFile = Join-Path $RunDir 'stop'
$IoPidFile = Join-Path $RunDir 'io_server.pid'
$WebotsPidFile = Join-Path $RunDir 'webots.pid'
$StopWaitS = 8

# ---------------------------------------------------------------- helpers

function Get-PythonCommand {
    # the stack's venv if it exists (README: python -m venv .venv), else the Windows launcher, else python on PATH
    $venv = Join-Path $Stack '.venv\Scripts\python.exe'
    if (Test-Path $venv) { return @($venv) }
    if (Get-Command py -ErrorAction SilentlyContinue) { return @('py', '-3') }
    return @('python')
}

# @(...) matters: PowerShell unrolls a one-item return (the venv case) into a string, and $PyCmd[0] would then be its first letter
$PyCmd = @(Get-PythonCommand)

function Get-PythonPrefix {
    if ($PyCmd.Count -gt 1) { return @($PyCmd[1..($PyCmd.Count - 1)]) }
    return @()
}

function Invoke-Py([string[]]$PyArgs) {
    & $PyCmd[0] (Get-PythonPrefix) $PyArgs
}

function Get-WslStackPath {
    # the stack as WSL sees it (/mnt/c/...), from wslpath in the distro
    $fwd = $Stack -replace '\\', '/'
    $out = & wsl.exe -d $Distro -- wslpath -a $fwd
    return (($out -join '') -replace '[\x00\r\n\s]', '')
}

function Invoke-Rover([string[]]$RoverArgs) {
    # runs scripts/rover.sh in WSL in the foreground; returns its exit code
    $wslStack = Get-WslStackPath
    & wsl.exe -d $Distro -- bash "$wslStack/scripts/rover.sh" @RoverArgs | Out-Host
    return $LASTEXITCODE
}

function Read-Pid([string]$File) {
    if (-not (Test-Path $File)) { return $null }
    $text = (Get-Content -Path $File -Raw).Trim()
    $id = 0
    if ([int]::TryParse($text, [ref]$id)) { return $id }
    return $null
}

function Wait-Gone([int[]]$Ids, [int]$Seconds) {
    $t0 = Get-Date
    while (((Get-Date) - $t0).TotalSeconds -lt $Seconds) {
        $alive = @($Ids | Where-Object { Get-Process -Id $_ -ErrorAction SilentlyContinue })
        if ($alive.Count -eq 0) { return }
        Start-Sleep -Milliseconds 500
    }
}

function Stop-Tree([int]$Id) {
    # taskkill /T: the process and everything it started (Webots launcher -> webots-bin)
    if (Get-Process -Id $Id -ErrorAction SilentlyContinue) {
        & taskkill.exe /PID $Id /T /F | Out-Null
    }
}

function Request-HostStop {
    # the stop file is how io_server.py exits cleanly (motors zeroed, devices closed); then the process tree is killed if it is still there
    if (-not (Test-Path $RunDir)) { New-Item -ItemType Directory -Path $RunDir | Out-Null }
    Set-Content -Path $StopFile -Value 'stop' -Encoding ascii
    $ids = @()
    foreach ($f in @($IoPidFile, $WebotsPidFile)) {
        $id = Read-Pid $f
        if ($null -ne $id) { $ids += $id }
    }
    Wait-Gone $ids $StopWaitS
    foreach ($id in $ids) { Stop-Tree $id }
    foreach ($f in @($IoPidFile, $WebotsPidFile, $StopFile)) {
        if (Test-Path $f) { Remove-Item $f -Force }
    }
}

function Stop-StackProcesses {
    # processes started from THIS stack folder whose PIDs were lost: io_server.py and webots_run.py (their Webots tree goes with them)
    $escaped = [regex]::Escape($Stack)
    $procs = Get-CimInstance Win32_Process -Filter "Name like 'python%'" -ErrorAction SilentlyContinue
    foreach ($p in $procs) {
        $cl = [string]$p.CommandLine
        if (($cl -match 'io_server\.py|webots_run\.py') -and ($cl -match $escaped)) {
            Write-Host "stopping PID $($p.ProcessId): $cl"
            Stop-Tree $p.ProcessId
        }
    }
}

# ---------------------------------------------------------------- commands

function Invoke-Check {
    $bad = 0
    Write-Host "Windows Python: $($PyCmd -join ' ')"
    foreach ($m in @('numpy', 'yaml', 'serial', 'cv2')) {
        Invoke-Py @('-c', "import $m")
        if ($LASTEXITCODE -eq 0) { Write-Host "  PASS  python module $m" } else { Write-Host "  FAIL  python module $m missing: pip install $m (in the stack venv)"; $bad = 1 }
    }
    $exe = $env:WEBOTS_EXE
    if (-not $exe) {
        $cfg = Join-Path $Stack 'config\robot.yaml'
        $exe = (Invoke-Py @('-c', "import yaml; print(yaml.safe_load(open(r'$cfg'))['webots_run']['exe'])") | Select-Object -Last 1)
    }
    if ($exe -and (Test-Path $exe)) { Write-Host "  PASS  Webots executable: $exe" }
    else { Write-Host "  WARN  Webots executable not found ($exe): needed only for 'up webots' (set WEBOTS_EXE or webots_run.exe in config\robot.yaml)" }
    Write-Host ''
    Write-Host 'WSL side:'
    $rc = Invoke-Rover @('check')
    if ($rc -ne 0) { $bad = 1 }
    return $bad
}

function Start-WebotsHost {
    # Webots with the controller in io-server mode; also what `rover.sh up webots` calls from inside WSL (command webots-start)
    if (-not (Test-Path $RunDir)) { New-Item -ItemType Directory -Path $RunDir | Out-Null }
    $script = Join-Path $Stack 'tools\webots_run.py'
    $argText = "`"$script`" --world $World --keep-open --realtime --env CATERPILLAR_IO_SERVER=1"
    if (-not $Headless) { $argText += ' --render' }
    if ($Stage -ge 0) { $argText += " --stage $Stage" }
    $prefix = (Get-PythonPrefix) -join ' '
    $allArgs = ($prefix + ' ' + $argText).Trim()
    # Through cmd.exe with its own redirection, started WITHOUT -Redirect*: those hand our output pipe to the child, and a caller in WSL
    # would then wait until Webots closes it. The recorded PID is cmd's; Stop-Tree takes Python and Webots with it.
    $log = Join-Path $RunDir 'webots.log'
    $line = "`"$($PyCmd[0])`" $allArgs > `"$log`" 2>&1"
    $p = Start-Process -FilePath $env:ComSpec -ArgumentList "/s /c `"$line`"" -WorkingDirectory $Stack -WindowStyle Hidden -PassThru
    Set-Content -Path $WebotsPidFile -Value $p.Id -Encoding ascii
    Write-Host "Webots started (io-server mode), PID $($p.Id), log logs\ros_run\webots.log. Keyboard in the 3D view: X = e-stop, C = clear."
}

function Stop-WebotsHost {
    $id = Read-Pid $WebotsPidFile
    if ($null -ne $id) { Stop-Tree $id; Write-Host "Webots stopped (PID $id)" }
    if (Test-Path $WebotsPidFile) { Remove-Item $WebotsPidFile -Force }
}

function Invoke-Up {
    if (-not (Test-Path $RunDir)) { New-Item -ItemType Directory -Path $RunDir | Out-Null }
    if (Test-Path $StopFile) { Remove-Item $StopFile -Force }            # a stop file left by an old run would stop the new one at once
    $hostRun = ($Mode -eq 'sim') -or ($Mode -eq 'hw')
    try {
        if ($hostRun) {
            $script = Join-Path $Stack 'io_server.py'
            $argText = "`"$script`" --source $Mode --stop-file `"$StopFile`""
            if ($Stage -ge 0) { $argText += " --stage $Stage" }
            if ($MaxPwm -gt 0) { $argText += " --max-pwm $MaxPwm" }
            $argText += " --log-file `"$(Join-Path $RunDir 'io_server.log')`""
            if ($Mode -eq 'hw') { $argText += " --tap-file `"$(Join-Path $RunDir 'motor_lines.txt')`"" }
            $prefix = (Get-PythonPrefix) -join ' '
            $allArgs = ($prefix + ' ' + $argText).Trim()
            $p = Start-Process -FilePath $PyCmd[0] -ArgumentList $allArgs -WorkingDirectory $Stack -NoNewWindow -PassThru
            Set-Content -Path $IoPidFile -Value $p.Id -Encoding ascii
            Write-Host "hardware host (io_server.py --source $Mode) started, PID $($p.Id)"
        }
        if ($Mode -eq 'webots') { Start-WebotsHost }
        $roverArgs = @('up', $Mode, '--no-server', '--nav', $Nav)
        if ($NoRviz) { $roverArgs += '--no-rviz' }
        if ($NoGui) { $roverArgs += '--no-gui' }
        if ($Stage -ge 0) { $roverArgs += @('--stage', "$Stage") }
        if ($Ai) { $roverArgs += @('--ai', $Ai) }
        if ($NoDashboard) { $roverArgs += '--no-dashboard' }
        if ($FloorMap) { $roverArgs += @('--floor-map', $FloorMap) }        # rover.sh checks the value
        $rc = Invoke-Rover $roverArgs
        Write-Host "ROS nodes ended with exit code $rc"
    }
    finally {
        Write-Host 'stopping the hardware host and Webots ...'
        Request-HostStop
        $null = Invoke-Rover @('down')
    }
}

function Invoke-Status {
    foreach ($f in @($IoPidFile, $WebotsPidFile)) {
        $id = Read-Pid $f
        if ($null -eq $id) { Write-Host "${f}: none" }
        elseif (Get-Process -Id $id -ErrorAction SilentlyContinue) { Write-Host "${f}: PID $id running" }
        else { Write-Host "${f}: PID $id (gone)" }
    }
    [void](Invoke-Rover @('status'))
}

function Invoke-Down {
    Request-HostStop
    Stop-StackProcesses
    $rc = Invoke-Rover @('down')
    return $rc
}

# ---------------------------------------------------------------- dispatch

switch ($Command) {
    'check'  { exit (Invoke-Check) }
    'setup'  { exit (Invoke-Rover @('fix-opencv')) }
    'setup-yolo' { exit (Invoke-Rover @('setup-yolo')) }
    'build'  { exit (Invoke-Rover @('build')) }
    'up'     { Invoke-Up; exit 0 }
    'status' { Invoke-Status; exit 0 }
    'down'   { exit (Invoke-Down) }
    'webots-start' { Start-WebotsHost; exit 0 }
    'webots-stop'  { Stop-WebotsHost; exit 0 }
}
