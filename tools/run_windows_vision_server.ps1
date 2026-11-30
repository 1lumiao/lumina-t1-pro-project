$ErrorActionPreference = 'Stop'
$python = Join-Path (Split-Path -Parent $PSScriptRoot) '.venv/gsam/Scripts/python.exe'
& $python -X utf8 (Join-Path $PSScriptRoot 't1_windows_vision_server.py') @args
exit $LASTEXITCODE
