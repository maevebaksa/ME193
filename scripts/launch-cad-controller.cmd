@echo off
cd /d "%~dp0.."
if not exist ".venv\Scripts\pythonw.exe" (
  echo Install the controller environment first. See docs\native-controller.md.
  pause
  exit /b 1
)
start "" ".venv\Scripts\pythonw.exe" -m me193.controller --demo --config configs/robot-cad-bracket.json --gaits gaits/cad-bracket --state-dir .local-cad-bracket-demo %*
