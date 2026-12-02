@echo off
setlocal
set "ROBOT_HOST=%~1"
if "%ROBOT_HOST%"=="" set "ROBOT_HOST=192.0.2.120"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0部署到小车.ps1" -RobotHost "%ROBOT_HOST%"
if errorlevel 1 (
  echo Deployment failed. Check the message above.
) else (
  echo Deployment completed.
)
pause
