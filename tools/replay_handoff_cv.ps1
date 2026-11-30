param(
    [Parameter(Mandatory)][string]$Video,
    [Parameter(Mandatory)][string]$Output,
    [Parameter(Mandatory)][int]$FirstFrame,
    [Parameter(Mandatory)][int]$LastFrame,
    [string]$Python = 'D:/anaconda3/python.exe'
)

$ErrorActionPreference = 'Stop'
$videoFile = (Resolve-Path -LiteralPath $Video).Path
$outputDir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
if (Test-Path -LiteralPath (Join-Path $outputDir 'frames')) {
    throw 'Choose an output directory without an existing frames subdirectory.'
}
$project = Split-Path -Parent $PSScriptRoot
$detectorPython = Join-Path $project '.venv/gsam/Scripts/python.exe'
$offlineStages = Join-Path $project 'runs/20261124_p4_takeout_handoff_cv_001'
$framesDir = Join-Path $outputDir 'frames'

function Invoke-CvStage {
    param([string]$Runtime, [string[]]$Arguments)
    & $Runtime -X utf8 -B @Arguments
    if ($LASTEXITCODE -ne 0) { throw "Offline CV stage failed ($LASTEXITCODE) in $($Arguments[0])" }
}

$previousModulePath = $env:PYTHONPATH
Push-Location $project
try {
    Invoke-CvStage $Python @("$offlineStages/prepare_frames.py", $videoFile, $framesDir,
        '--first', "$FirstFrame", '--last', "$LastFrame")
    Invoke-CvStage $Python @("$offlineStages/track.py", 'hands', $framesDir,
        '.cache/vision-models/hand_landmarker.task', "$outputDir/hand-tracks.json")
    Invoke-CvStage $detectorPython @('tools/detect_handoff_prompts.py', $framesDir,
        "$outputDir/hand-tracks.json", "$outputDir/automatic-prompts.json")
    $env:PYTHONPATH = (Resolve-Path '.cache/takeout-cv/deps').Path
    Invoke-CvStage $detectorPython @("$offlineStages/track.py", 'objects', $framesDir,
        '.cache/takeout-cv/weights/sam2.1_hiera_tiny.pt', "$outputDir/object-masks.npz",
        '--sam2-checkout', '.cache/takeout-cv/sam2', '--prompts', "$outputDir/automatic-prompts.json")
    $env:PYTHONPATH = $previousModulePath
    Invoke-CvStage $Python @("$offlineStages/score.py", $framesDir, $outputDir)
} finally {
    $env:PYTHONPATH = $previousModulePath
    Pop-Location
}
