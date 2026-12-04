@echo off
where python >nul 2>&1
if errorlevel 1 goto py_launcher
python -B -X utf8 "%~dp0run_tests.py" %*
exit /b %errorlevel%

:py_launcher
py -3 -B -X utf8 "%~dp0run_tests.py" %*
exit /b %errorlevel%
