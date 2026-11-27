@echo off
title FERRO 3c_capture_custom
set /p DEG=Window size: plus/minus how many degrees per joint (e.g. 45)? 
wsl -d Ubuntu-24.04 bash /mnt/c/Users/AKSHAY/Documents/project/ferro_jazzy_ws/run/3c_capture_custom.sh %DEG%
pause
