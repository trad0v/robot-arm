@echo off
setlocal DisableDelayedExpansion
set "WSL=%SystemRoot%\System32\wsl.exe"
if not exist "%WSL%" goto missing
echo Checking Ubuntu 24.04 in WSL. Finish Linux account setup if prompted.
"%WSL%" --distribution Ubuntu-24.04 --exec /bin/true
if errorlevel 1 goto missing
echo First run installs ROS 2 Jazzy and Gazebo in Ubuntu using sudo.
choice /C YN /M "Also fetch verified FTLC 0.4.25 and rebuild the C simulation before launch"
if errorlevel 3 goto failed
if errorlevel 2 goto replay
if errorlevel 1 goto compile
goto failed
:compile
"%WSL%" --distribution Ubuntu-24.04 --cd "%~dp0." --exec /bin/bash ./setup.sh --ftlc
if errorlevel 1 goto failed
exit /b 0
:replay
"%WSL%" --distribution Ubuntu-24.04 --cd "%~dp0." --exec /bin/bash ./setup.sh
if errorlevel 1 goto failed
exit /b 0
:missing
echo Could not start Ubuntu-24.04. Check wsl -l -v in PowerShell.
echo If missing, open PowerShell as Administrator and run
echo wsl --install -d Ubuntu-24.04
echo Restart if prompted. Open Ubuntu 24.04, create your user, then run this file again.
:failed
pause
exit /b 1
