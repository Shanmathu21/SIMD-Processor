@echo off
rem run_demo.bat - starts run_demo.ps1 from Command Prompt (or a double-click)
rem examples:  run_demo        run_demo -Scene B        run_demo -Scene C
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0run_demo.ps1" %*
if "%~1"=="" pause
