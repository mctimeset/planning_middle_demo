@echo off
setlocal
chcp 65001 >nul
title Planning Workbench - Building Demo
pushd "%~dp0.."
if errorlevel 1 goto failed
set "MARL_WORKBENCH_OUTPUTS=%CD%\.work\building_scenario\workbench_outputs"
python --version >nul 2>&1
if not errorlevel 1 goto python
py -3 --version >nul 2>&1
if not errorlevel 1 goto launcher
echo Python 3 is required. Please install Python and add it to PATH.
goto failed
:python
python "planning_middle_demo\workbench_server.py" --port 8770 --open --open-path "/?source=building_01231_parallel_lost15_20261216" %*
goto finished
:launcher
py -3 "planning_middle_demo\workbench_server.py" --port 8770 --open --open-path "/?source=building_01231_parallel_lost15_20261216" %*
:finished
set "RESULT=%errorlevel%"
popd
if not "%RESULT%"=="0" goto failed
pause
exit /b 0
:failed
echo Workbench failed to start. See the error above.
pause
exit /b 1
