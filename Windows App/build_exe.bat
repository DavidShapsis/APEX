@echo off
rem Builds dist\APEXMissionControl.exe. Run on a Windows PC with 64-bit Python
rem 3.11 or newer. The finished .exe runs on its own and does not need Python.
setlocal
cd /d "%~dp0"
echo Building APEX Mission Control .exe in %CD%
echo.

if exist ".venv\Scripts\python.exe" goto check
echo [1/3] Creating Python environment in .venv (silent, up to a minute)...
py -3.12 -m venv .venv 2>nul
if not exist ".venv\Scripts\python.exe" py -3 -m venv .venv 2>nul
if not exist ".venv\Scripts\python.exe" python -m venv .venv
if not exist ".venv\Scripts\python.exe" (
    echo.
    echo Could not create the environment. Install Python 3.12 64-bit from python.org first.
    pause
    exit /b 1
)

:check
".venv\Scripts\python.exe" -c "import sys, tkinter; sys.exit(0 if sys.version_info >= (3, 11) else 1)"
if errorlevel 1 (
    echo.
    echo This Python is older than 3.11 or has no Tkinter. Delete the .venv folder,
    echo install Python 3.12 64-bit from python.org, and run this again.
    pause
    exit /b 1
)

echo.
echo [2/3] Installing packages (needs internet, a few minutes the first time)...
".venv\Scripts\python.exe" -m pip install --upgrade pip
".venv\Scripts\python.exe" -m pip install -r requirements.txt pyinstaller==6.22.3
if errorlevel 1 (
    echo Package install failed. Check that the internet works, not APEXWifi, and see above.
    pause
    exit /b 1
)

echo.
echo [3/3] Building the .exe with PyInstaller (a few minutes)...
if exist "dist\APEXMissionControl.exe" del "dist\APEXMissionControl.exe"
if exist "dist\APEXMissionControl.exe" (
    echo The old .exe is in use. Close APEX Mission Control and run this again.
    pause
    exit /b 1
)
".venv\Scripts\python.exe" build_exe.py
if not exist "dist\APEXMissionControl.exe" (
    echo.
    echo Build failed. See the messages above.
    pause
    exit /b 1
)
echo.
echo Done: %CD%\dist\APEXMissionControl.exe
echo.
choice /c YN /m "Put a shortcut on the Desktop"
if errorlevel 2 goto end
powershell -NoProfile -Command "$d=[Environment]::GetFolderPath('Desktop'); $s=(New-Object -ComObject WScript.Shell).CreateShortcut((Join-Path $d 'APEX Mission Control.lnk')); $s.TargetPath=(Join-Path (Get-Location) 'dist\APEXMissionControl.exe'); $s.WorkingDirectory=(Join-Path (Get-Location) 'dist'); $s.Save()"
if errorlevel 1 (echo Could not create the shortcut.) else (echo Shortcut created.)

:end
pause
