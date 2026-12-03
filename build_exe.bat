@echo off
rem Builds dist\AntennaLOS.exe - a single file that runs on machines without Python.
rem Run this on an internet-connected Windows machine with Python 3.9+ installed.
cd /d "%~dp0"
python -m pip install --upgrade pyinstaller || goto :error
python -m PyInstaller --noconfirm --clean --onefile --name AntennaLOS ^
  --icon "icons\antenna_los.ico" ^
  --add-data "los_template.html;." ^
  --add-data "vendor\plotly.min.js;vendor" ^
  --add-data "icons\antenna_los.ico;icons" ^
  antenna_los.py || goto :error
echo.
echo Built dist\AntennaLOS.exe
goto :eof
:error
echo Build failed.
exit /b 1
