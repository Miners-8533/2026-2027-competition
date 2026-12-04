@echo off
rem Compiles and runs the pollen camera checks: the geometry, the calibration plan and the calibration fit (needs a JDK on the PATH). Run from the repo root.
if not exist build\visioncheck mkdir build\visioncheck
javac -d build\visioncheck TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PollenCameraModel.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PollenCameraFit.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PollenCalibrationPlan.java tools\vision\PollenCameraCheck.java || exit /b 1
java -cp build\visioncheck PollenCameraCheck
if errorlevel 1 exit /b 1
rem The log reader: a made-up calibration log from a known camera, written and read back.
javac -d build\visioncheck -cp build\visioncheck tools\vision\PollenCameraFitFromLog.java || exit /b 1
java -cp build\visioncheck PollenCameraFitFromLog --selftest
