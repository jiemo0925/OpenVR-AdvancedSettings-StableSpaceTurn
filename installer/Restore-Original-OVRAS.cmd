@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0Manage-StableST.ps1" -Mode Restore %*
set "STABLEST_EXIT=%ERRORLEVEL%"
pause
exit /b %STABLEST_EXIT%
