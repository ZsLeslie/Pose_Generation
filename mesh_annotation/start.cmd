@echo off
setlocal
cd /d "%~dp0.."
if exist "D:\Software\miniconda\envs\lidar\python.exe" (
    "D:\Software\miniconda\envs\lidar\python.exe" -B -m mesh_annotation %*
) else (
    python -B -m mesh_annotation %*
)
if errorlevel 1 pause
