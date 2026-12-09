# Gracefully stop a specific research run at an explicitly supplied UTC offset time.
param(
    [Parameter(Mandatory=$true)][string]$OutputDirectory,
    [Parameter(Mandatory=$true)][string]$Deadline
)
$ErrorActionPreference = 'Stop'
$taskDeadline = [DateTimeOffset]::Parse($Deadline)
while ([DateTimeOffset]::Now -lt $taskDeadline) {
    if (Test-Path -LiteralPath (Join-Path $OutputDirectory 'complete.json')) { exit 0 }
    $taskRemaining = ($taskDeadline - [DateTimeOffset]::Now).TotalSeconds
    Start-Sleep -Seconds ([Math]::Max(1, [Math]::Min(20, [Math]::Ceiling($taskRemaining))))
}
Set-Content -LiteralPath (Join-Path $OutputDirectory 'STOP') -Value ('Requested cutoff: ' + $Deadline)
Write-Output ('Graceful stop requested at ' + [DateTimeOffset]::Now.ToString('o'))
