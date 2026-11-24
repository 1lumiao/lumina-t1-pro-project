[CmdletBinding()]
param(
    [string]$Replay,
    [string[]]$Cue,
    [string]$Language = 'zh',
    [string]$VideoDevice,
    [string]$AudioDevice,
    [string]$Receipt,
    [switch]$Headless,
    [string]$PythonExecutable = 'D:/anaconda3/envs/torch_gpu/python.exe'
)

$ErrorActionPreference = 'Stop'
$projectDirectory = Split-Path -Parent $PSScriptRoot
$liveArguments = @('-X', 'utf8', '-m', 'tools.active_listening_live', '--language', $Language)
if ($Replay) {
    $liveArguments += @('--replay', (Resolve-Path -LiteralPath $Replay).Path)
}
foreach ($phrase in $Cue) {
    $liveArguments += @('--cue', $phrase)
}
if ($VideoDevice) {
    $liveArguments += @('--video-device', $VideoDevice)
}
if ($AudioDevice) {
    $liveArguments += @('--audio-device', $AudioDevice)
}
if ($Receipt) {
    $receiptPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Receipt)
    $liveArguments += @('--receipt', $receiptPath)
}
if ($Headless) {
    $liveArguments += '--headless'
}

Push-Location -LiteralPath $projectDirectory
try {
    & $PythonExecutable @liveArguments
    $listeningExit = $LASTEXITCODE
}
finally {
    Pop-Location
}
exit $listeningExit
