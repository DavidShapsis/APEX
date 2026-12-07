@echo off
rem Starts APEX Mission Control from source. The first run sets up a private
rem Python environment in .venv (needs internet once), later runs start fast.
cd /d "%~dp0"

if exist ".venv\Scripts\pythonw.exe" goto run

echo First run: creating the Python environment...
py -3.12 -m venv .venv 2>nul
if not exist ".venv\Scripts\python.exe" py -3 -m venv .venv 2>nul
if not exist ".venv\Scripts\python.exe" python -m venv .venv
if not exist ".venv\Scripts\python.exe" (
    echo.
    echo Could not find Python. Install Python 3.12 64-bit from python.org
    echo and tick "Add python.exe to PATH" in the installer, then run this again.
    pause
    exit /b 1
)

:run
".venv\Scripts\python.exe" -c "import PIL, imageio_ffmpeg" 2>nul
if errorlevel 1 (
    ".venv\Scripts\python.exe" -m pip install -r requirements.txt
    if errorlevel 1 (
        echo.
        echo Installing packages failed. Check the internet connection and run this again.
        pause
        exit /b 1
    )
)
start "" ".venv\Scripts\pythonw.exe" apex_launcher.py
