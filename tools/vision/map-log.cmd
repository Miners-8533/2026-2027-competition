@echo off
rem The floor map of an auto run, built again on the PC from the pictures in its log, printed and drawn on the field (needs a JDK on the PATH). Run from the repo root:
rem   tools\vision\map-log.cmd robot-logs\latest\auto.log                    the map as the robot built it
rem   tools\vision\map-log.cmd robot-logs\latest\auto.log miss=0.8 cellIn=2  the same pictures with other settings
rem   tools\vision\map-log.cmd robot-logs\latest\auto.log --at 12.5          the map as it was 12.5 s after Start
rem   tools\vision\map-log.cmd --selftest                                    a made-up field and drive, checked
if not exist build\visioncheck mkdir build\visioncheck
javac -d build\visioncheck TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PollenCameraModel.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\PoseHistory.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\FloorFrame.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\FloorMap.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\vision\FloorMaps.java tools\vision\FloorMapFromLog.java || exit /b 1
java -cp build\visioncheck FloorMapFromLog %*
