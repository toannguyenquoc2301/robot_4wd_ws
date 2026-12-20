@echo off
cd /d "%~dp0"
if not exist .venv\Scripts\python.exe (
  echo Dang tao moi truong .venv va cai thu vien...
  py -3 -m venv .venv || python -m venv .venv
  .venv\Scripts\python -m pip install -r requirements.txt
)
.venv\Scripts\python -m sim %*
pause
