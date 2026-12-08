@echo off
setlocal
rem 联调工具窗口 + 「真机执行」页。参数与 Start_Live_Tuning.cmd 相同（--connect 自动连接）。
if exist "E:\python314\python.exe" (
    "E:\python314\python.exe" "%~dp0live_execute.py" --connect
) else (
    python "%~dp0live_execute.py" --connect
)
if errorlevel 1 pause
