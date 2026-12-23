# Rebuild only. No programming, device reset, or changes to Keil settings.
param([string]$UV4 = "$env:LOCALAPPDATA\Keil_v5\UV4\UV4.exe")
$ErrorActionPreference = 'Stop'
if (!(Test-Path -LiteralPath $UV4 -PathType Leaf)) {
    throw "uVision not found. Supply -UV4 with the full path of UV4.exe."
}
$log = Join-Path $PSScriptRoot 'rebuild_keil.txt'
$started = [DateTime]::UtcNow
$job = Start-Process -FilePath $UV4 -WindowStyle Hidden -WorkingDirectory $PSScriptRoot -ArgumentList @(
    '-r','gcs.uvprojx','-t','gcs','-j0','-o','rebuild_keil.txt'
) -Wait -PassThru
if (Test-Path -LiteralPath $log) {
    Get-Content -LiteralPath $log
}
if ($job.ExitCode -notin 0,1) {
    throw "uVision Rebuild failed with exit code $($job.ExitCode). Check $log."
}
foreach ($name in 'gcs.elf','gcs.hex') {
    $output = Get-Item -LiteralPath (Join-Path $PSScriptRoot "gcs\$name")
    if ($output.Length -eq 0 -or $output.LastWriteTimeUtc -lt $started) {
        throw "Missing fresh output for $name."
    }
    Write-Output $output.FullName
}
