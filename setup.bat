@echo off
setlocal
set "VENV_DIR=%~dp0.venv"
set "VENV_PY=%VENV_DIR%\Scripts\python.exe"

if exist "%VENV_PY%" goto install
if exist "%VENV_DIR%\pyvenv.cfg" (
    echo The existing .venv has no Python for this OS. Move it aside and rerun setup. 1>&2
    "%~dp0host\finish.bat" 1
)
where python >nul 2>&1
if errorlevel 1 goto py_launcher
python -m venv "%VENV_DIR%"
if errorlevel 1 goto finish
goto install

:py_launcher
py -3 -m venv "%VENV_DIR%"
if errorlevel 1 goto finish

:install
"%VENV_PY%" -m pip install -r "%~dp0requirements.txt"
:finish
"%~dp0host\finish.bat" %errorlevel%
