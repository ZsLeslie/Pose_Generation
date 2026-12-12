@echo off
setlocal
cd /d "%~dp0"
if exist "D:\Software\miniconda\envs\lidar\python.exe" (
    "D:\Software\miniconda\envs\lidar\python.exe" -B annotate.py
) else (
    python -B annotate.py
)
if errorlevel 1 pause
