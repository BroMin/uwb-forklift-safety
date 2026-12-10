@echo off
setlocal
set "VENV_DIR=%~dp0.venv"
set "VENV_PY=%VENV_DIR%\Scripts\python.exe"

if exist "%VENV_PY%" goto install
if exist "%VENV_DIR%\pyvenv.cfg" (
    echo The existing .venv has no Python for this OS. Move it aside and rerun setup. 1>&2
    exit /b 1
)
where python >nul 2>&1
if errorlevel 1 goto py_launcher
python -m venv "%VENV_DIR%"
if errorlevel 1 exit /b %errorlevel%
goto install

:py_launcher
py -3 -m venv "%VENV_DIR%"
if errorlevel 1 exit /b %errorlevel%

:install
"%VENV_PY%" -m pip install -r "%~dp0requirements.txt"
exit /b %errorlevel%
