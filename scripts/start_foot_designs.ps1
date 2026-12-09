param([string]$Deadline = '2026-12-09T08:00:00-05:00')
$ErrorActionPreference = 'Stop'
$taskRoot = Split-Path -Parent $PSScriptRoot
$taskOutput = Join-Path $taskRoot 'artifacts\foot_design_research\run_v1'
if (Test-Path -LiteralPath (Join-Path $taskOutput 'manifest.json')) { throw 'Existing design study preserved; choose a new output path.' }
New-Item -ItemType Directory -Force -Path $taskOutput | Out-Null
$taskPython = Join-Path $taskRoot '.venv\Scripts\python.exe'
$taskScript = Join-Path $PSScriptRoot 'test_foot_designs.py'
$taskProcess = Start-Process -FilePath $taskPython -ArgumentList @('-u',('"' + $taskScript + '"'),'--out',('"' + $taskOutput + '"'),'--deadline',$Deadline) -WorkingDirectory $taskRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $taskOutput 'run.log') -RedirectStandardError (Join-Path $taskOutput 'error.log') -PassThru
$taskProcess.PriorityClass = 'AboveNormal'
$taskProcess.Id | Set-Content -LiteralPath (Join-Path $taskOutput 'process-id.txt')
Write-Output ('Started separate foot-design process ' + $taskProcess.Id + ' with cutoff ' + $Deadline)
