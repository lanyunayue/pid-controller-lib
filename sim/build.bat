@echo off
cd /d "%~dp0"
gcc -Wall -Wextra -O2 motor_sim.c pid.c -o motor_sim.exe
gcc -Wall -Wextra -O2 param_lab.c pid.c -o param_lab.exe -lm
if %errorlevel% neq 0 (echo BUILD FAILED & pause & exit /b 1)
echo.
echo === motor_sim: PID response curve ===
motor_sim.exe
echo.
echo === param_lab examples ===
param_lab.exe 2 0 0
param_lab.exe 2 0.5 0
param_lab.exe 5 0.5 0
param_lab.exe 25 0.5 0
pause
