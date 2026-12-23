@echo off
setlocal
cd /d "%~dp0"
set "PY=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -B -X utf8 Planner\viewer.py
if errorlevel 1 (
  echo Please check Planner\requirements.txt and the Python runtime.
  pause
)
