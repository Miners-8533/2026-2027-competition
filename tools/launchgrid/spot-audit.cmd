@echo off
rem The launch spot audit: what the 2-D launch grid knows at each launch spot the autos use (see the header of SpotAudit.java). Needs a JDK on the PATH. Run from the repo root.
rem   tools\launchgrid\spot-audit.cmd                       every auto launch spot
rem   tools\launchgrid\spot-audit.cmd spot BLUE_AUDIENCE 56 36
rem   tools\launchgrid\spot-audit.cmd around BLUE_AUDIENCE 56 36 12
if not exist build\spotaudit mkdir build\spotaudit
javac -d build\spotaudit TeamCode\src\main\java\org\firstinspires\ftc\teamcode\drive\LaunchGridMap.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\drive\LaunchGridData.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\subsystems\HiveTarget.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\subsystems\LaunchMap.java TeamCode\src\main\java\org\firstinspires\ftc\teamcode\math\*.java tools\launchgrid\SpotAudit.java || exit /b 1
java -cp build\spotaudit SpotAudit %*
