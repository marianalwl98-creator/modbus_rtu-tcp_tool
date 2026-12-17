@echo off
setlocal
cd /d "%~dp0"

if exist "%~dp0python\pythonw.exe" (
    start "" "%~dp0python\pythonw.exe" "%~dp0modbus_tcp_tool.py"
    exit /b 0
)

where pythonw >nul 2>nul
if %errorlevel%==0 (
    start "" pythonw "%~dp0modbus_tcp_tool.py"
    exit /b 0
)

where python >nul 2>nul
if %errorlevel%==0 (
    start "" python "%~dp0modbus_tcp_tool.py"
    exit /b 0
)

echo [ERROR] Python not found.
echo Keep the "python" folder next to this file, or install Python 3.
pause
exit /b 1
