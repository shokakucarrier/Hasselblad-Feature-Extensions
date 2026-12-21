@echo off
chcp 65001 >nul 2>&1
setlocal EnableExtensions

REM Hasselblad X2D 100C (Firmware 4.2.0) One-Click ADB Installer (Windows)
REM Supports double-click, CMD, and PowerShell without ExecutionPolicy restrictions.
REM Usage:
REM   install.bat                  # Launch interactive TUI (default: install, dry-run, diagnose, settings, uninstall)
REM   install.bat --install        # One-click full install (4.2.0 check + stock baseline check + confirm)
REM   install.bat --dry-run        # Read-only dry-run against connected camera (zero writes)
REM   install.bat --simulate-stock # Offline dry-run simulating a pure stock 4.2.0 camera
REM   install.bat --diagnose       # Read-only health diagnostics
REM   install.bat --uninstall      # Safely uninstall extensions & restore 100% stock 4.2.0 (supports --dry-run)

set "PYTHONUTF8=1"
set "PYTHONIOENCODING=utf-8"
set "SCRIPT_DIR=%~dp0"
set "TUI_SCRIPT=%SCRIPT_DIR%scripts\x2d_adb_tui.py"

set "PY_CMD="
set "PY_ARG="

where python >nul 2>&1
if not errorlevel 1 (
    python -c "import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)" >nul 2>&1
    if not errorlevel 1 (
        set "PY_CMD=python"
        goto :found_python
    )
)

where python3 >nul 2>&1
if not errorlevel 1 (
    python3 -c "import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)" >nul 2>&1
    if not errorlevel 1 (
        set "PY_CMD=python3"
        goto :found_python
    )
)

where py >nul 2>&1
if not errorlevel 1 (
    py -3 -c "import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)" >nul 2>&1
    if not errorlevel 1 (
        set "PY_CMD=py"
        set "PY_ARG=-3"
        goto :found_python
    )
)

echo [ERROR] Python 3.9+ is required.
echo         Please install Python 3 from https://www.python.org/downloads/ (check "Add Python to PATH").
set "RC=1"
goto :maybe_pause

:found_python
"%PY_CMD%" %PY_ARG% "%TUI_SCRIPT%" --auto-adb %*
set "RC=%ERRORLEVEL%"

:maybe_pause
echo %cmdcmdline% | find /i "/c" >nul
if not errorlevel 1 (
    echo.
    pause
)
exit /b %RC%
