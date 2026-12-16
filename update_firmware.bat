@echo off
setlocal
set "VENV_PY=%~dp0.venv\Scripts\python.exe"
if not exist "%VENV_PY%" (
    echo Project virtual environment is missing. Run setup.bat first. 1>&2
    pause
    exit /b 1
)
"%VENV_PY%" -B -X utf8 "%~dp0firmware\update_firmware.py" %*
set "RESULT=%errorlevel%"
if not "%RESULT%"=="0" pause
exit /b %RESULT%
