@echo off
rem OVRMC AutoCal installer - double-click this file. The work is done by scripts\install.ps1;
rem options given here are passed on (see the top of that file), e.g.  install.bat -Shortcuts no
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\install.ps1" -FromBatch %*
exit /b %ERRORLEVEL%
