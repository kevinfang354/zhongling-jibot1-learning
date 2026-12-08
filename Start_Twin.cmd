@echo off
setlocal
cd /d "%~dp0"
if exist "E:\python314\python.exe" (
    "E:\python314\python.exe" "%~dp0twin_server.py"
) else (
    python "%~dp0twin_server.py"
)
if errorlevel 1 pause
