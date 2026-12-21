[CmdletBinding()]
param(
    [switch]$Stop,
    [switch]$SecondVehicle,
    [int]$WsPort = 9090,
    [int]$CameraPort = 8080,
    [int]$AiPort = 8089
)

$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$stateDir = Join-Path $projectRoot '.mock-run'
$pidFile = Join-Path $stateDir 'pids.json'

function Stop-MockProcesses {
    if (-not (Test-Path -LiteralPath $pidFile)) { return }
    $state = Get-Content -LiteralPath $pidFile -Raw | ConvertFrom-Json
    foreach ($entry in @($state.vehicle, $state.vehicle2, $state.ai)) {
        if ($null -eq $entry) { continue }
        $process = Get-Process -Id ([int]$entry) -ErrorAction SilentlyContinue
        # Only stop a process that still looks like the mock we launched.
        if ($process -and $process.ProcessName -match '^python') {
            Stop-Process -Id $process.Id -Force -ErrorAction SilentlyContinue
        }
    }
    Remove-Item -LiteralPath $pidFile -Force -ErrorAction SilentlyContinue
}

if ($Stop) {
    Stop-MockProcesses
    Write-Host 'CarPilot mock services stopped.'
    exit 0
}

foreach ($tool in @('python', 'python3')) {
    $pythonCommand = Get-Command $tool -ErrorAction SilentlyContinue
    if ($pythonCommand) { break }
}
if (-not $pythonCommand) { throw 'Python 3 was not found in PATH.' }
$python = $pythonCommand.Source

# Make a second start replace the previous mocks cleanly, including on fixed ports.
Stop-MockProcesses
New-Item -ItemType Directory -Path $stateDir -Force | Out-Null
$vehicleLog = Join-Path $stateDir 'vehicle.log'
$vehicleErr = Join-Path $stateDir 'vehicle.err.log'
$vehicle2Log = Join-Path $stateDir 'vehicle2.log'
$vehicle2Err = Join-Path $stateDir 'vehicle2.err.log'
$aiLog = Join-Path $stateDir 'ai.log'
$aiErr = Join-Path $stateDir 'ai.err.log'
$commandLog = Join-Path $stateDir 'commands.jsonl'
$command2Log = Join-Path $stateDir 'commands-car2.jsonl'
foreach ($file in @($vehicleLog, $vehicleErr, $vehicle2Log, $vehicle2Err, $aiLog, $aiErr, $commandLog, $command2Log)) {
    Remove-Item -LiteralPath $file -Force -ErrorAction SilentlyContinue
}

$vehicleScript = Join-Path $projectRoot 'tools\mock_vehicle.py'
$aiScript = Join-Path $projectRoot 'tools\mock_ai_server.py'
$vehicleArgs = @(
    '-u', "`"$vehicleScript`"",
    '--ws-port', "$WsPort", '--http-port', "$CameraPort",
    '--label', '"CAR 01"',
    '--command-log', "`"$commandLog`""
)
$vehicle2Args = @(
    '-u', "`"$vehicleScript`"",
    '--ws-port', "$($WsPort + 1)", '--http-port', "$($CameraPort + 1)",
    '--label', '"CAR 02"',
    '--command-log', "`"$command2Log`""
)
$aiArgs = @('-u', "`"$aiScript`"", '--host', '0.0.0.0', '--port', "$AiPort")
$vehicle = Start-Process -FilePath $python -ArgumentList $vehicleArgs -WorkingDirectory $projectRoot `
    -RedirectStandardOutput $vehicleLog -RedirectStandardError $vehicleErr -WindowStyle Hidden -PassThru
$vehicle2 = $null
if ($SecondVehicle) {
    $vehicle2 = Start-Process -FilePath $python -ArgumentList $vehicle2Args -WorkingDirectory $projectRoot `
        -RedirectStandardOutput $vehicle2Log -RedirectStandardError $vehicle2Err -WindowStyle Hidden -PassThru
}
$ai = Start-Process -FilePath $python -ArgumentList $aiArgs -WorkingDirectory $projectRoot `
    -RedirectStandardOutput $aiLog -RedirectStandardError $aiErr -WindowStyle Hidden -PassThru
@{
    vehicle = $vehicle.Id
    vehicle2 = if ($null -ne $vehicle2) { $vehicle2.Id } else { $null }
    ai = $ai.Id
} | ConvertTo-Json | Set-Content -LiteralPath $pidFile -Encoding UTF8

Start-Sleep -Seconds 2
try {
    $vehicleStatus = (Invoke-WebRequest "http://127.0.0.1:$CameraPort/mock/status" -UseBasicParsing -TimeoutSec 3).StatusCode
    $vehicle2Status = if ($SecondVehicle) {
        (Invoke-WebRequest "http://127.0.0.1:$($CameraPort + 1)/mock/status" -UseBasicParsing -TimeoutSec 3).StatusCode
    } else { 200 }
    $aiStatus = (Invoke-WebRequest "http://127.0.0.1:$AiPort/health" -UseBasicParsing -TimeoutSec 3).StatusCode
    if ($vehicleStatus -ne 200 -or $vehicle2Status -ne 200 -or $aiStatus -ne 200) { throw 'Health check returned a non-200 response.' }
} catch {
    Stop-MockProcesses
    $details = @($vehicleErr, $vehicle2Err, $aiErr) | Where-Object { Test-Path $_ } | ForEach-Object { Get-Content -LiteralPath $_ -ErrorAction SilentlyContinue }
    throw "Mock services failed to start. $($_.Exception.Message)`n$($details -join "`n")"
}

Write-Host "Mock vehicle ready: ws://127.0.0.1:$WsPort/  camera http://127.0.0.1:$CameraPort/"
if ($SecondVehicle) {
    Write-Host "Mock vehicle 2:    ws://127.0.0.1:$($WsPort + 1)/  camera http://127.0.0.1:$($CameraPort + 1)/  (CAR 02)"
}
Write-Host "Mock AI ready:      http://127.0.0.1:$AiPort/v1  (model: mock-robot, any non-empty key)"
Write-Host "State and logs:     $stateDir"
Write-Host 'Inside MuMu use host 10.0.2.2 for the vehicle, camera and custom AI Base URL.'
Write-Host 'Stop with: .\scripts\start-mock.ps1 -Stop'
