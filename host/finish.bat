@echo off
setlocal
set "RESULT=%~1"
rem Only cmd.exe and this check share the console when Explorer opens a new window.
rem Return immediately in an existing terminal or when input/output is redirected.
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoLogo -NoProfile -NonInteractive -Command ^
    "if ([Console]::IsInputRedirected -or [Console]::IsOutputRedirected) { exit 0 };" ^
    "$api = Add-Type -Name ConsoleWindow -Namespace Launcher -PassThru -MemberDefinition '[System.Runtime.InteropServices.DllImport(\"kernel32.dll\")] public static extern uint GetConsoleProcessList(uint[] ids, uint count);';" ^
    "if ($api::GetConsoleProcessList([uint32[]]@(0,0), 2) -gt 2) { exit 0 }; exit 1"
if errorlevel 1 pause
exit /b %RESULT%
