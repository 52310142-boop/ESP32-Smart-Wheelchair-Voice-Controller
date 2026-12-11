@echo off
rem Double-click: compile + upload wheelchair_main to COM5, then open the Serial Monitor.
rem Other port / sketch:  flash.bat COM7   or   flash.bat COM5 tests\gps_test
set PORT=%1
if "%PORT%"=="" set PORT=COM5
set SKETCH=%2
if "%SKETCH%"=="" set SKETCH=wheelchair_main
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0flash.ps1" -Port %PORT% -Sketch %SKETCH%
pause
