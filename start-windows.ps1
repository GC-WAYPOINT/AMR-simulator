param(
    [switch]$Stop,
    [string]$RobotId = 'AMR-001',
    [string]$Map = 'maps/empty_hall1/fms_map.json',
    [double]$X = 3,
    [double]$Y = 3
)

$ErrorActionPreference = 'Stop'
$repo = $PSScriptRoot
$stateDir = Join-Path $repo '.run'
$stateFile = Join-Path $stateDir 'windows-session.json'
$msysBin = 'C:\msys64\clang64\bin'
$msysTools = 'C:\msys64\usr\bin'
$mujocoBin = Join-Path $repo 'robot\third_party\mujoco\lib'
$robotExe = Join-Path $repo 'build\bin\robot_client.exe'
$viewerPython = Join-Path $repo '.venv\Scripts\pythonw.exe'

if ($Stop) {
    if (-not (Test-Path $stateFile)) { Write-Host '실행 중인 Windows 세션 기록이 없습니다.'; return }
    $state = Get-Content $stateFile -Raw | ConvertFrom-Json
    foreach ($entry in @($state.viewer, $state.robot, $state.broker)) {
        if (-not $entry) { continue }
        $process = Get-CimInstance Win32_Process -Filter "ProcessId=$($entry.pid)" -ErrorAction SilentlyContinue
        if ($process -and $process.ExecutablePath -eq $entry.path) {
            Stop-Process -Id $entry.pid -Force
        }
    }
    Remove-Item -LiteralPath $stateFile
    Write-Host '시뮬레이터 세션을 종료했습니다.'
    return
}

if (Test-Path $stateFile) {
    throw "기존 세션 기록이 있습니다. 먼저 .\start-windows.ps1 -Stop 을 실행하세요."
}
foreach ($path in @($robotExe, $viewerPython, $mujocoBin, (Join-Path $msysBin 'mosquitto.exe'))) {
    if (-not (Test-Path $path)) { throw "필요한 파일이 없습니다: $path" }
}
$mapPath = Join-Path $repo $Map
if (-not (Test-Path $mapPath)) { throw "맵 파일이 없습니다: $mapPath" }

New-Item -ItemType Directory -Force -Path $stateDir, (Join-Path $repo 'logs') | Out-Null
$oldPath = $env:PATH
$env:PATH = "$msysBin;$msysTools;$mujocoBin;$oldPath"
$started = @()
try {
    $broker = Start-Process -FilePath (Join-Path $msysBin 'mosquitto.exe') `
        -ArgumentList @('-c', 'broker/mosquitto.conf', '-v') -WorkingDirectory $repo `
        -WindowStyle Hidden -RedirectStandardError (Join-Path $repo 'logs\windows-broker.log') -PassThru
    $started += @{ pid = $broker.Id; path = (Join-Path $msysBin 'mosquitto.exe') }
    $ready = $false
    for ($i = 0; $i -lt 30; $i++) {
        try {
            $socket = [Net.Sockets.TcpClient]::new('127.0.0.1', 1883)
            $socket.Dispose()
            $ready = $true
            break
        } catch { Start-Sleep -Milliseconds 200 }
    }
    if (-not $ready) { throw 'MQTT 브로커가 1883 포트에서 시작되지 않았습니다.' }

    $robot = Start-Process -FilePath $robotExe `
        -ArgumentList @('--id', $RobotId, '--map', $Map, '--x', "$X", '--y', "$Y", '--gui') `
        -WorkingDirectory $repo -PassThru
    $started += @{ pid = $robot.Id; path = $robotExe }
    Start-Sleep -Milliseconds 700
    if ($robot.HasExited) { throw "로봇 프로세스가 종료됐습니다 (코드 $($robot.ExitCode))." }

    $env:PATH = $oldPath
    $viewer = Start-Process -FilePath $viewerPython `
        -ArgumentList @('tools/fleet_monitor_qt.py', "../$Map", '--fms=') `
        -WorkingDirectory (Join-Path $repo 'viewer') -PassThru
    $started += @{ pid = $viewer.Id; path = $viewerPython }
    Start-Sleep -Milliseconds 700
    if ($viewer.HasExited) { throw "뷰어 프로세스가 종료됐습니다 (코드 $($viewer.ExitCode))." }

    @{ broker = $started[0]; robot = $started[1]; viewer = $started[2] } |
        ConvertTo-Json | Set-Content -LiteralPath $stateFile -Encoding utf8
    Write-Host "시뮬레이터 실행됨: 로봇 $RobotId, 맵 $Map"
    Write-Host '종료: .\start-windows.ps1 -Stop'
} catch {
    foreach ($entry in $started) {
        Stop-Process -Id $entry.pid -Force -ErrorAction SilentlyContinue
    }
    throw
} finally {
    $env:PATH = $oldPath
}
