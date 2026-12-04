# Pollen vision (prototype)

**Status: a prototype, started 2026-12-03. No match opmode uses any of it. The Limelight 3A is on the robot since 2026-12-03, but its mount numbers are NOT RECORDED, so `PollenCamera.LIMELIGHT_PRESENT` stays false (the user: until the mount numbers are given), and nothing here has run on the robot.** The geometry, the calibration plan and the fit are checked on a PC ([tools.md](tools.md) section 7).

## 1. The aim

Find loose yellow pollen on the tiles during the autonomous period with a camera, and know where each one is on the field, so the robot can drive to it and take it in.

- At the start of a match all 40 pollen are in the flowers, the gardens or the robots, so loose pollen in autonomous come from missed launches (and from a tipping hive, if it spills). The floor around the hive on our own half is where to look.
- **Map first, track last.** A sighting is turned into a field position and kept in a map; the existing drive-to-pose goes there. Following the pollen in the picture is for the last foot only, where the pollen is about to leave the picture.
- Only our own half is used in autonomous (rule G402), so a sighting that lands on the other half or outside the walls is dropped.

**Built so far:** the camera's geometry, the way to calibrate it, and the opmode that records the calibration data. **Not built:** the Limelight pipeline itself (it is set up in the camera's web interface once the camera is here), the map, any driving to a pollen, any use in an auto.

## 2. The camera

A Limelight 3A on top of the robot, looking forward and down, configured as `limelight` ([robot_design/hub-configuration.md](../robot_design/hub-configuration.md)).

What the code relies on, from Limelight's documentation (read 2026-12-03):

| Fact | Consequence |
|---|---|
| 640 x 480, 90 frames a second, a picture of 54.5 x 42 deg, no lights of its own | the yellow threshold depends on the venue's light; exposure must be fixed, not automatic |
| A **rolling shutter** | a picture taken while the robot moves is skewed: calibration samples are taken with the robot still |
| A color pipeline reports each blob's angles from the picture's center: tx to the right, ty up, as **view-plane angles** (tx = atan(sideways / forward), ty = atan(up / forward)) | the geometry of section 3 |
| The plain tx and ty are measured from the **crosshair**, which the web interface can move | the code uses the "no crosshair" angles, from the principal pixel |
| The sign of a single blob's ty is given both ways (up in the theory page, down in the results specification) | `PollenCamera.TY_UP_POSITIVE`; the calibration fit reports which is true |
| With several blobs the pipeline's sort mode picks the first (by default the largest) | the calibration uses the first blob, or the one nearest the prediction (`PICK_NEAREST_TO_PREDICTED`) |
| A blob's corners (its pixel size) are sent only with "Send Raw Corners" on | the width and height in the log are empty without it |
| A result carries its capture latency and targeting latency; the SDK adds the parse latency and the staleness | their sum is about the age of the picture; the turning test measures it |
| The camera plugs into the Control Hub's USB 3.0 port and appears as an "Ethernet Device" on a scan | hub configuration |

**The wrapper** (`PollenCamera`) is the only code that talks to the Limelight. With the switch off, or with no device of that name, it does not exist and nothing talks to the camera. It never waits for the camera (the SDK polls it on its own thread at 100 Hz) and never throws: a camera that stops answering gives an invalid frame. A frame holds whether it is valid, when it reached the hub, the four latencies, the pipeline it came from, and the blobs (angles from the picture's center, the size, and the pixel width and height when sent).

**The mount values are placeholders** (the camera is on the robot since 2026-12-03, but where is NOT RECORDED): lens 3 in ahead of the robot's origin, 0 in to the left, 16 in up; pitched 25 deg down, yaw 0, roll 0. The lens position is to come from CAD or a tape, the three angles from the calibration.

**How far down it must look** (lens 16 in up, 3 in ahead of the origin; a pollen straight ahead, at least 4 deg inside the picture):

| Tilt down | Usable from | to |
|---|---|---|
| 10 deg | 32 in | the far wall (the top of the picture is above the floor) |
| 15 deg | 26 in | the far wall |
| 20 deg | 22 in | 282 in |
| 25 deg | 19 in | 107 in |
| 30 deg | 17 in | 66 in |

About 25 deg sees the whole of our half from 19 in on and keeps the far wall and the crowd out of the picture.

## 3. Geometry

`PollenCameraModel`, pure maths.

- **Robot frame:** x forward, y to the left, z up from the tiles, origin at the robot's origin on the floor.
- **Mount:** where the lens is (forward, left, height) and how it is turned: yaw about the vertical (positive = it looks left), then pitch down about its own left-right axis, then roll about its line of sight (positive = its left side is higher).
- **A pollen is seen at the height of its center:** 1.4 in above the tiles (a 2.8 in ball).
- **Floor to picture:** the vector from the lens to the point, expressed along the camera's forward, left and up axes; tx = atan2(-left, forward), ty = atan2(up, forward). A point behind the camera has no picture point.
- **Picture to floor:** the line of sight forward - tan(tx) left + tan(ty) up is followed to the plane at the pollen's center height. A picture point at or above the horizon has no floor point.
- **Field to robot and back** with the robot's pose.
- **Apparent size:** a ball of diameter d at distance D from the lens looks 2 asin(d / 2D) wide: a second, independent estimate of the distance from the blob's size.

On the picture's center line this is Limelight's own distance formula, d = (h2 - h1) / tan(a1 + a2).

**How fast the error grows:** a camera 16 in up is off about 1 in per degree of tilt at 24 in and about 4.5 in per degree at 60 in. A mount that is 2.3 deg off in pitch, 1.6 deg in yaw and 1.2 deg in roll puts a pollen 3 in off at 24 in and 13 in off at 60 in; after the fit it is within a few tenths of an inch (the PC check, with 0.2 deg of noise on every angle).

## 4. Calibration

### 4.1 What is fitted

`PollenCameraFit`, pure maths, run on the robot at the end of a calibration and by the PC tool from the log.

- **Input:** looks at ONE pollen whose field position is known: for each, the robot's pose and the picture angles the camera reported.
- **Fitted by default:** the camera's three angles, and the pollen's field position, held near where it was placed (an inch away counts like 0.25 deg of picture error, about 2 in of freedom).
- **Kept fixed by default:** the lens position. A sideways lens offset and a sideways pollen offset look alike unless the pollen is seen from different directions; the plan's first look gives a second direction, but only weakly (the check: the two are 0.97 correlated).
- **Method:** least squares on the picture angles, Levenberg-Marquardt, numerical Jacobian. The result has every value with its standard error, the residual (rms and worst), and the two fitted values that are most alike.
- **The sign of ty:** the fit is run with ty as given and with it negated; the better one is kept and reported.
- **Refused:** fewer samples than needed, or a sample behind the camera.

A lens that is really 0.6 in further forward, 0.5 in to the left and 0.4 in lower than assumed is taken up by the fitted angles: the floor positions are then within 0.8 in out to 60 in (the PC check). So a rough lens position is enough.

**The delay** (`fitDelaySec`): while the robot turns, a picture that is some milliseconds old shows the pollen where it was. The error of tx against the prediction from the pose at the moment of reading, over how fast the prediction changes, gives the delay.

### 4.2 The plan

`PollenCalibrationPlan`, pure geometry, blue frame (red is turned 180 deg). The user's choices of 2026-12-03:

| | |
|---|---|
| Start | the standard rear-wall auto start, (-63.4, 16, 0 deg): the drivers already place the robot there |
| Pollen | the tile seam crossing in the middle of our half, (0, 48): a known field point with no measuring |
| First look | 8 in ahead of the start (the robot cannot turn with its back on the wall), 64 in from the pollen |
| Seam stops | on the pollen's seam, 54, 45, 36, 27 and 18 in from it |
| Looks per stop | 5: the robot turns in place so the pollen is at -20, -10, 0, +10, +20 deg from straight ahead; every other stop sweeps the other way |
| Turning test | at 36 in |

30 looks at 6 stops. The plan refuses itself when a viewpoint is nearer the pollen than the robot's turning circle (12.0 in) plus the pollen plus 3 in, outside the allowed rectangle (x -64 to 0, y 8 to 62), or too near the rear wall to turn. With these values the turning circle stays 11.3 in or more from the hive's foot bar.

With the assumed 25 deg tilt, 25 of the 30 looks have the pollen at least 4 deg inside the picture; the 18 in stop is at the picture's lower edge.

### 4.3 The opmode

**Pollen Camera Calibration**: [support-opmodes.md](support-opmodes.md) section 1.3.

## 5. Parameters

| Name | Value |
|---|---|
| Camera switch | off |
| Device name / pipeline / poll rate | `limelight` / 0 / 100 Hz |
| ty positive up | true (to be confirmed by the first calibration) |
| Lens forward / left / height (placeholders) | 3.0 / 0.0 / 16.0 in |
| Pitch down / yaw / roll (placeholders) | 25 / 0 / 0 deg |
| Picture | 54.5 x 42 deg |
| Pollen diameter | 2.8 in |

## 6. What comes next

1. The camera is mounted (2026-12-03); record the lens position (NOT RECORDED) in [robot_design/](../robot_design/README.md); set up the yellow color pipeline in the web interface (fixed exposure; hue for the pollen's yellow; fullness and aspect ratio of a ball; "Send Raw Corners" on).
2. Run the calibration opmode once without the camera (it drives and logs the predicted picture), then with it; enter the three angles.
3. The map: sightings into field positions, merged, aged out, dropped outside our half. Logged only at first.
4. Drive to the nearest mapped pollen in a test opmode.
5. A use in an auto. Every auto that finished at the Novi Qualifier took 26.9 to 29.1 s, so this replaces a step or rescues a short one; it is not extra time.

**Open:** where the lens is; whether the Control Hub's USB 3.0 port is free; whether touching pollen (one merged blob) need more than the blob's size to count; what the pipeline does with yellow that is not pollen.
