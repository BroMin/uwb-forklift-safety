@echo off
setlocal
set "VENV_PY=%~dp0..\.venv\Scripts\python.exe"
if not exist "%VENV_PY%" (
    echo Project virtual environment is missing. Run setup.bat first. 1>&2
    "%~dp0..\host\finish.bat" 1
)
"%VENV_PY%" -B -X utf8 "%~dp0run_tests.py" %*
"%~dp0..\host\finish.bat" %errorlevel%
