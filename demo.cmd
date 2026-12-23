@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Esegui prima install.cmd
  pause
  exit /b 1
)
".venv\Scripts\python.exe" demo.py %*
set "RESULT=%ERRORLEVEL%"
pause
exit /b %RESULT%
