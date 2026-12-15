@echo off
setlocal
chcp 65001 >nul
title Update Planning Workbench
pushd "%~dp0"
if errorlevel 1 goto failed
python --version >nul 2>&1
if not errorlevel 1 goto python
py -3 --version >nul 2>&1
if not errorlevel 1 goto launcher
echo Python 3 is required. Please install Python and add it to PATH.
goto failed
:python
python -X utf8 "planning_middle_demo\tools\update_checkout.py"
goto finished
:launcher
py -3 -X utf8 "planning_middle_demo\tools\update_checkout.py"
:finished
set "RESULT=%errorlevel%"
popd
pause
exit /b %RESULT%
:failed
echo Update could not start. See the error above.
pause
exit /b 1
