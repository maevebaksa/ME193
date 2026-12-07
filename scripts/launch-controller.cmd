@echo off
cd /d "%~dp0.."
if not exist ".venv\Scripts\pythonw.exe" (
  echo Install the project environment first. See docs\native-controller.md.
  pause
  exit /b 1
)
if "%~1"=="" (
  start "" ".venv\Scripts\pythonw.exe" -m me193.controller --demo
) else (
  start "" ".venv\Scripts\pythonw.exe" -m me193.controller %*
)
