@echo off
title FERRO 19_plan_test
echo started %date% %time% > "%~dp0logs\19_bat.log"
wsl -d Ubuntu-24.04 bash /mnt/c/Users/AKSHAY/Documents/project/ferro_jazzy_ws/run/19_plan_test.sh
pause
