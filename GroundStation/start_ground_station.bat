@echo off
cd /d "%~dp0"
set "PY=D:\Python\Python_3.14.10\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" ground_station.py
if errorlevel 1 pause
