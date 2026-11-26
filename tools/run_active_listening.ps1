[CmdletBinding(DefaultParameterSetName = 'Video')]
param(
    [Parameter(Mandatory, Position = 0, ParameterSetName = 'Video')]
    [string]$Video,
    [Parameter(Mandatory, ParameterSetName = 'Demo')]
    [switch]$Demo,
    [string]$OutputDirectory,
    [string]$Language,
    [double]$TargetX = 0.5,
    [string]$PythonExecutable,
    [string]$FFmpeg = 'ffmpeg',
    [string]$FFprobe = 'ffprobe'
)

$ErrorActionPreference = 'Stop'
$projectDirectory = Split-Path -Parent $PSScriptRoot
. (Join-Path $PSScriptRoot 'active_listening_python.ps1')
$PythonExecutable = Resolve-ActiveListeningPython $PythonExecutable $projectDirectory
if ($Demo) {
    $Video = Join-Path $projectDirectory '.cache/active-listening/acceptance/center-left.mp4'
    if (-not (Test-Path -LiteralPath $Video -PathType Leaf)) {
        throw 'The local demo is absent. Use -Video with a local clip. See docs/ACTIVE_LISTENING_HANDOFF.md.'
    }
}
$videoPath = (Resolve-Path -LiteralPath $Video).Path
$numberFormat = [System.Globalization.CultureInfo]::InvariantCulture
$listeningArguments = @('-X', 'utf8', '-m', 'tools.active_listening', $videoPath, '--target-x', $TargetX.ToString($numberFormat),
    '--ffmpeg', $FFmpeg, '--ffprobe', $FFprobe)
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
