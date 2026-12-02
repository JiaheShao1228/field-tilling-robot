@echo off
cd /d "%~dp0"
set "LC_MESSAGES=zh_CN"
python app.py
if errorlevel 1 pause
