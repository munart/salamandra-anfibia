@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  py -3.12 -m venv .venv || python -m venv .venv || goto fail
)
set "PY=.venv\Scripts\python.exe"
"%PY%" -c "import sys; sys.exit(sys.version_info[:2] != (3,12))" || goto version
"%PY%" -m pip install --index-url https://download.pytorch.org/whl/cpu torch==2.15.0 || goto fail
"%PY%" -m pip install -r requirements.txt || goto fail
"%PY%" -m pip check || goto fail
"%PY%" demo.py --check || goto fail
echo Installazione completata. Avvia demo.cmd.
pause
exit /b 0
:version
echo Installa Python 3.12 a 64 bit e ricrea .venv con py -3.12 -m venv .venv
:fail
echo Installazione interrotta. Controlla il messaggio precedente.
pause
exit /b 1
