@echo off
rem The PC test of the mechanisms (specs/tools.md, section 2.1): the robot's REAL Mechanisms, Pusher, Flywheel, Intake, Ramp, ElementCounter on fake hardware and simulated time, and a golden trace to compare with.
rem Needs a JDK on the PATH and Python. Run from the repo root. Arguments go to MechSim:
rem   tools\mechsim\run-mechsim.cmd list                     the scenarios
rem   tools\mechsim\run-mechsim.cmd run load4-fire           print a scenario's trace
rem   tools\mechsim\run-mechsim.cmd check                    run every scenario and compare with its golden trace (tools\mechsim\golden); exit code 1 on a difference
rem   tools\mechsim\run-mechsim.cmd record [scenario]        write the golden trace(s): only when a change of behavior is MEANT
if not exist build\mechsim\cp.txt python -I tools\mechsim\setup_sdk.py || exit /b 1
set /p CP=<build\mechsim\cp.txt
if exist build\mechsim\classes rmdir /s /q build\mechsim\classes
mkdir build\mechsim\classes
javac -proc:none -nowarn -Xprefer:source -cp "%CP%" -d build\mechsim\classes -sourcepath "tools\mechsim\stubs;tools\dash\stubs;TeamCode\src\main\java" tools\mechsim\MechSim.java || exit /b 1
java -cp "build\mechsim\classes;%CP%" MechSim %*
