@echo off
title FERRO 17_attach_canalyst (keep open)
cd /d "%~dp0"
echo === %date% %time% > logs\17_attach.log
usbipd list >> logs\17_attach.log 2>&1
start "FERRO WSL keepalive (keep open)" /min wsl -d Ubuntu-24.04 -e sleep 86400
timeout /t 6 /nobreak >nul
echo --- attach >> logs\17_attach.log
usbipd attach --wsl --hardware-id 04d8:0053 >> logs\17_attach.log 2>&1
echo exit %errorlevel% >> logs\17_attach.log
wsl -d Ubuntu-24.04 lsusb >> logs\17_attach.log 2>&1
echo Attached. Keeping it attached - leave this window open.
usbipd attach --wsl --hardware-id 04d8:0053 --auto-attach
pause
