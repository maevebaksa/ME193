# One low-priority worker, finite six-hour search, no robot connection.
$ErrorActionPreference = 'Stop'
$taskRoot = Split-Path -Parent $PSScriptRoot
$taskPython = Join-Path $taskRoot '.venv\Scripts\python.exe'
$taskScript = Join-Path $PSScriptRoot 'optimize_foot_catch.py'
$taskOutput = Join-Path $taskRoot 'artifacts\foot_catch_research\overnight_v1'
if (Test-Path -LiteralPath (Join-Path $taskOutput 'manifest.json')) {
    throw 'Existing experiment preserved. Choose a new output directory before starting another.'
}
New-Item -ItemType Directory -Force -Path $taskOutput | Out-Null
$taskArguments = @('-u', ('"' + $taskScript + '"'), '--out', ('"' + $taskOutput + '"'), '--hours', '6', '--budget', '2000')
$taskProcess = Start-Process -FilePath $taskPython -ArgumentList $taskArguments -WorkingDirectory $taskRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskOutput 'run.log') -RedirectStandardError (Join-Path $taskOutput 'error.log') -PassThru
$taskProcess.PriorityClass = 'BelowNormal'
$taskProcess.Id | Set-Content -LiteralPath (Join-Path $taskOutput 'process-id.txt')
Write-Output ('Started research process ' + $taskProcess.Id + '. It stops after its six-hour search budget or 2000 proposals, then writes reports.')
