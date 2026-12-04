@echo off
rem The report of a Pollen Camera Calibration run: the camera's angles, every look's error and the camera's delay (needs a JDK on the PATH). Run from the repo root:
rem   tools\vision\fit-log.cmd robot-logs\latest\bringup.log
if not exist build\visioncheck mkdir build\visioncheck
javac -d build\visioncheck TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PollenCameraModel.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PollenCameraFit.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PollenCalibrationPlan.java tools\vision\PollenCameraFitFromLog.java || exit /b 1
java -cp build\visioncheck PollenCameraFitFromLog %*
