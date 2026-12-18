@echo off
rem Starts the APEX simulator, then open http://127.0.0.1:5000/sim
rem To use the Windows app, connect it to 127.0.0.1 port 5000.
cd /d "%~dp0"
where py >nul 2>nul
if %errorlevel%==0 (
    py -3 apex_sim.py %*
) else (
    python apex_sim.py %*
)
pause
