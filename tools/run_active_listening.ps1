[CmdletBinding(DefaultParameterSetName = 'Video')]
param(
    [Parameter(Mandatory, Position = 0, ParameterSetName = 'Video')]
    [string]$Video,
    [Parameter(Mandatory, ParameterSetName = 'Demo')]
    [switch]$Demo,
    [string]$OutputDirectory,
    [string]$Language,
    [double]$TargetX = 0.5,
    [string]$PythonExecutable = 'D:/anaconda3/envs/torch_gpu/python.exe'
)

$ErrorActionPreference = 'Stop'
$projectDirectory = Split-Path -Parent $PSScriptRoot
if ($Demo) {
    $Video = Join-Path $projectDirectory '.cache/active-listening/acceptance/center-left.mp4'
}
$videoPath = (Resolve-Path -LiteralPath $Video).Path
$numberFormat = [System.Globalization.CultureInfo]::InvariantCulture
$listeningArguments = @('-X', 'utf8', '-m', 'tools.active_listening', $videoPath, '--target-x', $TargetX.ToString($numberFormat))
if ($Language) {
    $listeningArguments += @('--language', $Language)
}
if ($OutputDirectory) {
    $outputPath = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputDirectory)
    $listeningArguments += @('--out-dir', $outputPath)
}

Push-Location -LiteralPath $projectDirectory
try {
    & $PythonExecutable @listeningArguments
    $listeningExit = $LASTEXITCODE
}
finally {
    Pop-Location
}
exit $listeningExit
