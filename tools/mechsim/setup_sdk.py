"""Finds the FTC SDK the robot build already downloaded and writes the class path for tools/mechsim (2026-12-07).

The PC test of the mechanisms (tools/mechsim/MechSim.java) compiles the robot's real source against the REAL SDK classes, so nothing of the SDK is copied into the repository: this script unpacks
classes.jar from the RobotCore, Hardware and FtcCommon AARs in the Gradle cache (run `gradlew :TeamCode:compileDebugJavaWithJavac` once so that the cache has them), takes the dashboard jars from the same
cache, and the Android platform jar from local.properties' sdk.dir (or ANDROID_HOME). The result is build/mechsim/sdk/ and build/mechsim/cp.txt (the class path, the Android jar FIRST: the SDK's own jars
carry a few android.* classes that would hide the real ones). Run from the repo root; tools/mechsim/run-mechsim.cmd runs it when cp.txt is missing.
"""
import glob
import os
import sys
import zipfile

OUT = os.path.join("build", "mechsim", "sdk")


def newest(pattern):
    found = sorted(glob.glob(pattern, recursive=True), key=os.path.getmtime)
    return found[-1] if found else None


def main():
    gradle = os.path.join(os.path.expanduser("~"), ".gradle", "caches", "modules-2", "files-2.1")
    jars = []
    for module in ("RobotCore", "Hardware", "FtcCommon"):
        aar = newest(os.path.join(gradle, "org.firstinspires.ftc", module, "*", "*", module + "-*.aar"))
        if not aar:
            sys.exit("The %s AAR is not in %s: build the robot app once (gradlew :TeamCode:compileDebugJavaWithJavac)." % (module, gradle))
        dest = os.path.join(OUT, module)
        os.makedirs(dest, exist_ok=True)
        with zipfile.ZipFile(aar) as z:
            with open(os.path.join(dest, "classes.jar"), "wb") as f:
                f.write(z.read("classes.jar"))
        jars.append(os.path.abspath(os.path.join(dest, "classes.jar")))
    dash_aar = newest(os.path.join(gradle, "com.acmerobotics.dashboard", "dashboard", "*", "*", "dashboard-*.aar"))
    dash_core = newest(os.path.join(gradle, "com.acmerobotics.dashboard", "core", "*", "*", "core-*.jar"))
    if dash_aar:
        dest = os.path.join(OUT, "dashboard")
        os.makedirs(dest, exist_ok=True)
        with zipfile.ZipFile(dash_aar) as z:
            with open(os.path.join(dest, "classes.jar"), "wb") as f:
                f.write(z.read("classes.jar"))
        jars.append(os.path.abspath(os.path.join(dest, "classes.jar")))
    if dash_core and not dash_core.endswith("-sources.jar"):
        jars.append(dash_core)
    sdk = os.environ.get("ANDROID_HOME") or os.environ.get("ANDROID_SDK_ROOT")
    if os.path.exists("local.properties"):
        with open("local.properties", encoding="utf-8") as props:
            for line in props:
                if line.startswith("sdk.dir="):
                    sdk = line.split("=", 1)[1].strip().replace(chr(92) + chr(92), chr(92)).replace(chr(92) + ":", ":")
    if not sdk:
        sdk = os.path.join(os.path.expanduser("~"), "AppData", "Local", "Android", "Sdk")
    android = newest(os.path.join(sdk, "platforms", "android-*", "android.jar"))
    if not android:
        sys.exit("No android.jar under %s/platforms: install an Android platform with the SDK manager." % sdk)
    cp = ";".join([os.path.abspath(android)] + jars)
    with open(os.path.join("build", "mechsim", "cp.txt"), "w", encoding="utf-8") as f:
        f.write(cp.replace("\\", "/"))
    print("class path written to build/mechsim/cp.txt (%d jars, Android jar first)" % (len(jars) + 1))


if __name__ == "__main__":
    main()
