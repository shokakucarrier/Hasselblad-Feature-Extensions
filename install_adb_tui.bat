@echo off
setlocal
chcp 65001 >nul
set "SCRIPT_DIR=%~dp0"
where py >nul 2>nul
if %errorlevel%==0 (
    py -3 "%SCRIPT_DIR%scripts\x2d_adb_tui.py" %*
    exit /b %errorlevel%
)
python "%SCRIPT_DIR%scripts\x2d_adb_tui.py" %*
exit /b %errorlevel%
