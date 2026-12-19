param(
    [Parameter(Mandatory = $true)]
    [string]$DllPath,

    [Parameter(Mandatory = $true)]
    [string]$DumpbinPath
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path -LiteralPath $DllPath -PathType Leaf)) {
    throw "Plugin DLL was not found: $DllPath"
}
if (-not (Test-Path -LiteralPath $DumpbinPath -PathType Leaf)) {
    throw "dumpbin was not found: $DumpbinPath"
}

$output = & $DumpbinPath /nologo /exports $DllPath 2>&1
if ($LASTEXITCODE -ne 0) {
    throw "dumpbin failed with exit code $LASTEXITCODE. Output: $($output -join [Environment]::NewLine)"
}

$exportTable = $output -join [Environment]::NewLine
$requiredExports = @(
    "scs_input_init",
    "scs_input_shutdown",
    "scs_telemetry_init",
    "scs_telemetry_shutdown"
)

foreach ($symbol in $requiredExports) {
    $escaped = [regex]::Escape($symbol)
    if ($exportTable -notmatch "(?m)^\s*\d+\s+\d+\s+[0-9A-Fa-f]+\s+$escaped\s*$") {
        throw "Required SCS export '$symbol' is missing from $DllPath."
    }
}

Write-Host "Verified all required SCS plugin exports in $DllPath."
