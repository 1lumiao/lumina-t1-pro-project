param(
    [switch]$UseVerifiedMirror,
    [string[]]$Name,
    [ValidateRange(1, 86400)]
    [int]$TimeoutSeconds = 600,
    [ValidateRange(1, 30)]
    [int]$MaxAttempts = 6
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
$config = Get-Content -Raw -LiteralPath (Join-Path $root 'configs/gsam.json') | ConvertFrom-Json
$assetDirectory = Join-Path $root $config.asset_directory
$entries = $config.assets.PSObject.Properties
foreach ($file in $Name) {
    if ($file -notin $entries.Name) { throw "Unknown GSAM asset $file" }
}

$failed = $false
foreach ($entry in $entries) {
    if ($Name -and $entry.Name -notin $Name) { continue }
    $destination = Join-Path $assetDirectory $entry.Name
    $partial = "$destination.partial"
    $expected = $entry.Value.sha256
    if (Test-Path -LiteralPath $destination -PathType Leaf) {
        $actual = (Get-FileHash -Algorithm SHA256 -LiteralPath $destination).Hash.ToLowerInvariant()
        if ($actual -ne $expected) { throw "SHA256 mismatch for $($entry.Name)" }
        Write-Output "$($entry.Name) $actual"
        continue
    }

    New-Item -ItemType Directory -Force -Path (Split-Path -Parent $destination) | Out-Null
    $url = $entry.Value.url
    if ($UseVerifiedMirror) {
        $url = $url.Replace('https://huggingface.co/', 'https://hf-mirror.com/')
    }
    $downloaded = $false
    if (Test-Path -LiteralPath $partial -PathType Leaf) {
        $downloaded = (Get-FileHash -Algorithm SHA256 -LiteralPath $partial).Hash -eq $expected
    }
    for ($attempt = 1; -not $downloaded -and $attempt -le $MaxAttempts; $attempt++) {
        $response = curl.exe --fail --location --silent --show-error --continue-at - --connect-timeout 15 --speed-limit 4096 --speed-time 45 --max-time $TimeoutSeconds --output $partial --write-out '%{http_code}|%header{retry-after}' $url
        $curlCode = $LASTEXITCODE
        if ($curlCode -eq 0) {
            $downloaded = $true
            break
        }

        $httpCode, $retryAfter = "$response".Trim().Split('|', 2)
        $partialSize = 0
        if (Test-Path -LiteralPath $partial -PathType Leaf) {
            $partialSize = (Get-Item -LiteralPath $partial).Length
        }
        Write-Warning "$($entry.Name) attempt $attempt/$MaxAttempts, curl $curlCode, HTTP $httpCode, $partialSize bytes saved."
        $transient = $httpCode -eq '429' -or $httpCode -match '^5\d\d$' -or $curlCode -in 5,6,7,18,28,35,52,55,56,92
        if (-not $transient -or $attempt -eq $MaxAttempts) { break }

        $delay = [Math]::Min(300, 20 * [Math]::Pow(2, $attempt - 1))
        $retrySeconds = 0
        $retryDate = [DateTimeOffset]::MinValue
        if ([int]::TryParse($retryAfter, [ref]$retrySeconds)) {
            $delay = [Math]::Max($delay, $retrySeconds)
        } elseif ([DateTimeOffset]::TryParse($retryAfter, [ref]$retryDate)) {
            $delay = [Math]::Max($delay, [Math]::Ceiling(($retryDate - [DateTimeOffset]::UtcNow).TotalSeconds))
        }
        if ($httpCode -eq '429' -and -not $retryAfter) { $delay = [Math]::Max($delay, 90) }
        Start-Sleep -Seconds $delay
    }
    if (-not $downloaded) {
        $failed = $true
        continue
    }
    $actual = (Get-FileHash -Algorithm SHA256 -LiteralPath $partial).Hash.ToLowerInvariant()
    if ($actual -ne $expected) { throw "SHA256 mismatch for downloaded $($entry.Name)" }
    Move-Item -LiteralPath $partial -Destination $destination
    Write-Output "$($entry.Name) $actual"
}

if ($failed) { exit 1 }
