@echo off
rem OVRMC AutoCal uninstaller - double-click this file. The work is done by scripts\uninstall.ps1;
rem options given here are passed on (see the top of that file), e.g.  uninstall.bat -List
set "OVRMC_HERE=%~dp0"
rem Leave the programs folder so that it can be removed (no setlocal: that would return to it at the end).
cd /d "%TEMP%" 2>nul
powershell -NoProfile -ExecutionPolicy Bypass -File "%OVRMC_HERE%scripts\uninstall.ps1" -FromBatch %*
exit /b %ERRORLEVEL%
