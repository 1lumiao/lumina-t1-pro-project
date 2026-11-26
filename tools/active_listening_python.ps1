function Resolve-ActiveListeningPython {
    param([string]$Requested, [string]$ProjectDirectory)

    if ($Requested) {
        if (Test-Path -LiteralPath $Requested -PathType Leaf) {
            return (Resolve-Path -LiteralPath $Requested).Path
        }
        $application = Get-Command $Requested -CommandType Application -ErrorAction SilentlyContinue
        if ($application) { return $application[0].Source }
        throw "Python executable not found: $Requested. See docs/ACTIVE_LISTENING_HANDOFF.md."
    }

    $projectPython = Join-Path $ProjectDirectory '.venv/active-listening/Scripts/python.exe'
    $legacyPython = 'D:/anaconda3/envs/torch_gpu/python.exe'
    foreach ($candidate in @($projectPython, $legacyPython)) {
        if (Test-Path -LiteralPath $candidate -PathType Leaf) { return $candidate }
    }
    $application = Get-Command python.exe -CommandType Application -ErrorAction SilentlyContinue
    if ($application) { return $application[0].Source }
    throw 'Set -PythonExecutable to the active-listening Python environment. See docs/ACTIVE_LISTENING_HANDOFF.md.'
}
