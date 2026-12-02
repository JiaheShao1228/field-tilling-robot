@echo off
setlocal
cd /d "%~dp0"
set "TARKBOT_PROFILE=orin"
set "LC_MESSAGES=zh_CN"
python app.py
if errorlevel 1 pause
