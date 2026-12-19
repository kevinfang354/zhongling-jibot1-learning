@echo off
setlocal
cd /d "%~dp0"
if exist "E:\python314\python.exe" (
    "E:\python314\python.exe" -B "%~dp0twin_server.py" --offline --deli
) else (
    python -B "%~dp0twin_server.py" --offline --deli
)
if errorlevel 1 pause

