@echo off
rem Builds dist\AntennaLOS.exe - a single file that runs on machines without Python.
rem Uses .venv\Scripts\python.exe if a .venv with PyInstaller exists (set it up with:
rem   uv venv .venv  and  uv pip install --python .venv\Scripts\python.exe pyinstaller).
rem Otherwise uses the system Python 3.9+ and installs PyInstaller with pip (needs internet).
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
  set "PY=.venv\Scripts\python.exe"
  ".venv\Scripts\python.exe" -m PyInstaller --version >nul 2>&1 || (
    echo .venv has no PyInstaller. Install it with:
    echo   uv pip install --python .venv\Scripts\python.exe pyinstaller
    goto :error
  )
) else (
  set "PY=python"
  python -m pip install --upgrade pyinstaller || goto :error
)
"%PY%" -m PyInstaller --noconfirm --clean --onefile --name AntennaLOS ^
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
