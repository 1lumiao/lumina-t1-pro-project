param(
    [Parameter(Mandatory)][string]$Case,
    [Parameter(Mandatory)][string]$Output,
    [string]$Model = 'ACE-BRAIN-6',
    [string]$Python = 'python',
    [ValidateSet('cpu', 'cuda')][string]$Gsam,
    [ValidateSet('cpu', 'cuda')][string]$SamDevice = 'cuda',
    [switch]$SelectionFormatHint
)

$ErrorActionPreference = 'Stop'
$argsForReplay = @((Join-Path $PSScriptRoot 'replay_bumble.py'), $Case, '--output', $Output, '--ace-model', $Model)
if ($Gsam) { $argsForReplay += @('--gsam', $Gsam, '--sam-device', $SamDevice) }
if ($SelectionFormatHint) { $argsForReplay += '--selection-format-hint' }

$previousKey = $env:LUMINA_ACE_API_KEY
try {
    if (-not $previousKey) {
        $secret = Read-Host 'Enter your ACE Hub API Key' -AsSecureString
        $env:LUMINA_ACE_API_KEY = [System.Net.NetworkCredential]::new('', $secret).Password
    }
    & $Python @argsForReplay
    $exitCode = $LASTEXITCODE
}
finally {
    $env:LUMINA_ACE_API_KEY = $previousKey
}
exit $exitCode
