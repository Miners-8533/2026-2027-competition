# Pollen vision (prototype)

**Status: a prototype, started 2026-12-03. Nothing it finds changes what the robot does. The Limelight 3A is on the robot and switched on in the code since 2026-12-06 (`PollenCamera.LIMELIGHT_PRESENT` true); its mount values are FITTED from calibration runs, not measured. The calibration has run on the robot (2026-12-06). The floor map of section 7 is built (2026-12-06) and logs in every auto; it was in the autos run on 2026-12-08 (13 logs with `MAPSETUP`, 4998 `MAPF` picture lines) and 2026-12-10 (7 logs with `MAPSETUP` and `MAP` lines, no `MAPF` line: no pictures); what it mapped has not been examined.** The geometry, the calibration plan, the fit and the floor map are checked on a PC ([tools.md](tools.md) section 7).

## 1. The aim

Find loose yellow pollen on the tiles during the autonomous period with a camera, and know where each one is on the field, so the robot can drive to it and take it in.

- At the start of a match all 40 pollen are in the flowers, the gardens or the robots, so loose pollen in autonomous come from missed launches (and from a tipping hive, if it spills). The floor around the hive on our own half is where to look.
- **Map first, track last.** A sighting is turned into a field position and kept in a map; the existing drive-to-pose goes there. Following the pollen in the picture is for the last foot only, where the pollen is about to leave the picture.
- Only our own half is used in autonomous (rule G402), so a sighting that lands on the other half or outside the walls is dropped.

**Built so far:** the camera's geometry, the way to calibrate it, the opmode that records the calibration data, the three pipelines in the camera's web interface (0 yellow pollen, 1 red nectar, 2 blue nectar), and the floor map, which only logs (section 7). **Not built:** any driving to a pollen, any use of the map by an auto.

## 2. The camera

A Limelight 3A on top of the robot, looking forward and down, configured as `limelight` ([robot_design/hub-configuration.md](../robot_design/hub-configuration.md)).

What the code relies on, from Limelight's documentation (read 2026-12-03):

| Fact | Consequence |
|---|---|
| 640 x 480, 90 frames a second in the documentation (the camera in use delivers about 53 pictures a second: 50 to 62 fps in the six calibration logs of 2026-12-06, section 7.3), a picture of 54.5 x 42 deg, no lights of its own | the yellow threshold depends on the venue's light; exposure must be fixed, not automatic |
| A **rolling shutter** | a picture taken while the robot moves is skewed: calibration samples are taken with the robot still |
| A color pipeline reports each blob's angles from the picture's center: tx to the right, ty up, as **view-plane angles** (tx = atan(sideways / forward), ty = atan(up / forward)) | the geometry of section 3 |
| The plain tx and ty are measured from the **crosshair**, which the web interface can move | the code uses the "no crosshair" angles, from the principal pixel |
| The sign of a single blob's ty is given both ways (up in the theory page, down in the results specification) | `PollenCamera.TY_UP_POSITIVE`; the calibration fit reports which is true |
| With several blobs the pipeline's sort mode picks the first (by default the largest) | the calibration uses the first blob, or the one nearest the prediction (`PICK_NEAREST_TO_PREDICTED`) |
| A blob's corners (its pixel size) are sent only with "Send Raw Corners" on | the width and height in the log are empty without it |
| A result carries its capture latency and targeting latency; the SDK adds the parse latency and the staleness | their sum is about the age of the picture; the turning test measures it |
| The camera plugs into the Control Hub's USB 3.0 port and appears as an "Ethernet Device" on a scan | hub configuration |

**The wrapper** (`PollenCamera`) is the only code that talks to the Limelight. With the switch off, or with no device of that name, it does not exist and nothing talks to the camera. It never waits for the camera (the SDK polls it on its own thread at 100 Hz) and never throws: a camera that stops answering gives an invalid frame. A frame holds whether it is valid, when it reached the hub, the four latencies, the pipeline it came from, and the blobs (angles from the picture's center, the size, and the pixel width and height when sent).

**The mount values are FITTED, not measured** (2026-12-06, from the calibration run of 01:36 with three known pollen; residual 0.52 deg rms): lens 2.15 in ahead of the robot's origin, 4.19 in to the left, 11.51 in up; pitched 22.03 deg down, yaw -3.21, roll -1.84. With them the top of the picture is 1 deg below the horizon (nothing above the lens' height is ever seen) and the bottom meets the floor about 11 in ahead of the lens. Height and pitch are 0.9 alike in the fit; a tape on the lens would settle them.

**How far down it must look** (the table from before the camera was mounted: lens 16 in up, 3 in ahead of the origin; a pollen straight ahead, at least 4 deg inside the picture):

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

- **Input:** looks at ONE pollen whose field position is known: for each, the robot's pose and the picture angles the camera reported. (The mount in use, section 2, was fitted on 2026-12-06 from the 01:36 run with THREE known pollen at once, residual 0.52 deg rms. The script that combined the three pollen is not in the repository, so that fit cannot be reproduced from it; `PollenCameraFit` takes one pollen's looks per call.)
- **Fitted by default:** the camera's three angles, and the pollen's field position, held near where it was placed (an inch away counts like 0.25 deg of picture error, about 2 in of freedom).
- **Kept fixed by default:** the lens position. A sideways lens offset and a sideways pollen offset look alike unless the pollen is seen from different directions; the plan's first look gives a second direction, but only weakly (the check: the two are 0.97 correlated). When the pollen is placed exactly, `PollenCameraFit.anglesAndLens()` fits the three angles and the lens position (left, height, forward) with the pollen held where it was placed, and the opmode logs the result as `CAL FIT LENS` (2026-12-06; the lens values are to be checked with a tape).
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
| Camera switch | on (2026-12-06) |
| Device name / poll rate | `limelight` / 100 Hz |
| Pipelines | 0 yellow pollen, 1 red nectar, 2 blue nectar |
| ty positive up | true (the fit of 2026-12-06 kept this sign) |
| Lens forward / left / height (fitted) | 2.15 / 4.19 / 11.51 in |
| Pitch down / yaw / roll (fitted) | 22.03 / -3.21 / -1.84 deg |
| Picture | 54.5 x 42 deg |
| Pollen / nectar diameter | 2.8 / 3.6 in |
| Floor map switch / nectar too | on / off (pollen only) |
| Floor map: with nectar on, pollen dwell / nectar pictures / give up | 400 ms / 2 / 300 ms |
| Floor map: report every / most clusters of a kind in a report | 5 s / 20 (`REPORT_MAX_PER_KIND`) |
| Floor map: log every picture / extra delay added to a picture's age | on (`LOG_FRAMES`, what the PC tool builds the map from) / 0 ms (`EXTRA_DELAY_MS`) |
| Floor map: the map's own numbers | section 7.2 (`FloorMap.Settings`) |

## 6. What comes next

1. Done: the camera is mounted and its pipelines are set up; the calibration has run and the fitted mount is entered. Still open: the lens position measured with a tape (NOT RECORDED) in [robot_design/](../robot_design/README.md).
2. Done (built; in the auto logs of 2026-12-08 and 2026-12-10, not examined): the floor map, log only (section 7).
3. Run an auto, photograph the field when it ends, and hold the photo against the picture `map-log.cmd` draws from the log. Refine the map's numbers on the PC from the logged pictures.
4. Drive to the best mapped cluster in a test opmode, re-aiming from the live picture on the way.
5. A use in an auto. Every auto that finished at the Novi Qualifier took 26.9 to 29.1 s, so this replaces a step or rescues a short one; it is not extra time.

**Open:** the lens position by tape; what the pipeline does with yellow that is not pollen; the open points of the floor map (section 7.6).

## 7. The floor map (log only)

**Status: built 2026-12-06, the app builds, the PC self test passes. It ran in the autos of 2026-12-08 (13 logs, with camera pictures: 4998 `MAPF` lines) and 2026-12-10 (7 logs, no `MAPF` line); its reports have not been examined against what was on the floor. It only logs: nothing it finds changes what an auto does.**

### 7.1 The aim and the user's rulings (2026-12-06)

- The field's state is not known ahead and changes during the auto: elements are picked up, others fall from the hive. So the map is built **online, on the robot, in the autonomous period**.
- **Passive.** While an auto drives its known pickups, the camera maps whatever it passes. The map is for later in the same auto, when a few extra elements are wanted for one more tip.
- **No fading with time.** A place keeps what was seen there until the camera looks at it again; when the robot drives to a cluster the camera points at it, and the new picture says whether it is still there.
- **Clusters, not single balls.** Touching pollen merge into one blob, and that is fine: a dense cluster is a good thing to gather in one pass. The map says where the clusters are, about how many elements each holds, and which way each is long.
- **First step: log only.** Every auto maps and logs; after the auto the logged map is held against a photo of the field, and the mapping is refined on a PC from the logged pictures, without the robot.

### 7.2 The map

`FloorMap`, pure maths, one per kind; `FloorMaps` holds them (the pollen only by default; red and blue nectar too with `FloorMapper.NECTAR` on).

- **A grid** of 3 in cells over the field. Each cell holds *evidence* that an element lies in it.
- **A sighting adds.** A blob is placed on the floor with the robot's pose at the moment the picture was TAKEN (the pose history, section 7.3). How well it is placed is worked out per blob: along the line of sight the error is the camera's pitch doubt times a factor that grows with the square of the distance (0.7 deg is about 1.7 in at 36 in, 4.5 in at 60 in, 11 in at 96 in); across it, the bearing doubt times the distance; both grow with the robot's speed and turn rate. The evidence of one sighting is spread over the cells the element may be in, so a near sighting adds a sharp peak and a far one a faint streak. A sighting placed worse than 3 in counts in proportion.
- **A clear view of empty floor subtracts.** A cell well inside the picture (3 deg from its edge), near enough (fully out to 36 in, not at all beyond 72 in), and outside every blob's possible area, loses evidence. This removes an element that was taken, and cuts a far sighting's streak down to the element once the robot is closer. Not applied inside the hive's supports (they hide the floor), nor from a picture with 30 or more blobs (the camera may have left some out).
- **Unseen floor keeps its value.**
- **The floor under the robot is empty** (its rectangle plus 2 in): what was there was taken in or pushed away.
- **Only a new viewpoint counts:** a picture is used when the robot has moved 1.5 in or turned 3 deg since the last one used, or 0.5 s has passed. Pictures from the same place repeat the same error.
- **A picture taken in a turn faster than 200 deg/s is not used.**
- **A blob is not placed** when it is at the picture's edge (cut off; it still keeps its floor from counting as empty), above the horizon, farther than 96 in, more than 2 in outside the walls, or smaller than 0.3 of one ball at its distance (specks). One bigger than 25 balls is something big and near: not placed, and the floor behind it does not count as empty.
- **How many elements:** a blob's size against the size of one ball at its distance (a lone pollen measures 0.62 of the full disc: the calibration run of 2026-12-06 01:36, 92 blobs from 18 to 95 in). Each cell keeps an average, over about 8 pictures, of how many elements the pictures put in it; it starts again when something appears on floor that was empty.

**A cluster** is a patch of neighbouring cells with evidence of 0.4 or more. It has a center (weighted by evidence), a length and a width along its long axis, the axis' direction, an element count (the sum of its cells' averages), the number of pictures, and how far apart the robot's viewpoints were. It is **confirmed** with a total evidence of 2.5 and 3 pictures in one cell; only sightings placed within 4.5 in (out to about 58 in) count as pictures, so a cluster seen only from afar is never confirmed.

**Something above the floor** (an element in another robot, in a flower) is placed too far away, and its place moves when the robot moves. The map cannot reject it from one viewpoint: such a cluster shows a small viewpoint spread (under 12 in is marked "one viewpoint" in the picture).

### 7.3 On the robot

`FloorMapper` (subsystems), created in INIT by both auto bases (`AutonSolo`, `AutonDuoBase`), so every auto has it.

- **Nothing here may slow or stop an auto.** Starting the camera, switching its pipeline and stopping it are HTTP requests the SDK waits on (up to 15 s when the camera hangs): they run on the mapper's own thread. The auto's loop only reads the result the SDK last received. An error in the mapper switches it off for the run and is logged. Its time is the `floor_map` section of the loop profile.
- **Off** with `FloorMapper.ENABLED` false, with the camera switch off, or with no camera configured: then nothing talks to the camera.
- **The pose history** (`PoseHistory`) keeps the last 64 loop poses. A picture's pose is the one at now minus its age (capture + targeting + parse + staleness, about 57 ms; right within about 1 ms, section 7.5), interpolated, with the speed and turn rate there.
- **A picture is used once.** The SDK asks the camera 100 times a second and stamps every answer with a new hub time, and the camera takes about 53 pictures a second: by the hub time 35 to 47 % of the "new" results are the last picture again, 7 to 14 ms older than they report. `PollenCamera.isNew()` (and `latestIfNew()` on it) knows a picture by what it holds (the camera's capture and targeting times, the number of blobs, the first blob's angles) and gives each one once. The capture and targeting times alone change 50 times a second with no blob in view.
- **The pipelines.** The camera runs one at a time: 0 pollen, 1 red nectar, 2 blue nectar. **Only the pollen is mapped** (the user, 2026-12-06: only pollen matters for now; `FloorMapper.NECTAR` false): the camera stays on pipeline 0, every picture goes into the pollen map, and the reports hold the pollen only. With `NECTAR` true the mapper stays on the pollen for 400 ms, takes 2 pictures of one nectar color, returns to the pollen, and takes the other color next time; every result names its pipeline, so no picture goes into the wrong map, and a nectar color gets one look in about 1.2 s.
- **From Start** (pictures taken before are dropped) until the opmode ends, also while the robot stands after its actions.
- **The INIT screen** has one line: whether the camera is sending pictures.

**Log lines** (events):

| Line | Holds |
|---|---|
| `MAPSETUP name=value ...` | the camera's mount, the pipelines and ball diameters, every setting of the map |
| `MAPF,...` | one picture, at most one per loop (the camera sends 53 a second, an auto loops about 45 to 50 times a second, so an auto's log about doubles in size): `MAPF,<seq>,<pipeline>,<t since Start>,<the picture's age ms>,<x>,<y>,<heading deg>` (the pose at the picture), `<x>,<y>,<heading deg>` (the pose when read), `<vx>,<vy>,<turn rate deg/s>`, then the number of blobs, then for each blob `<tx>,<ty>,<size in millionths of the picture>,<pixel width>,<pixel height>` |
| `MAP <label> at <t> s \| ...` | a report in words, one line per kind: clusters, pictures used and not, blobs placed and dropped by reason, the share of the floor seen |
| `MAPC,<label>,...` | one cluster of a report: `MAPC,<label>,<t s>,<kind: pollen, red or blue>,<rank>,<C confirmed or u>,<x>,<y>,<elements>,<evidence>,<cells>,<length>,<width>,<axis deg>,<pictures>,<viewpoint spread>,<first seen s>,<last sighted s>,<last looked at s>,<place>` |
| `FLOOR MAP ...` | on / off, done (pictures per kind, pipeline switches), errors |

Reports are written every 5 s (`periodic`), when the auto's actions finish (`actions finished`) and when the opmode ends (`final`). The robot builds its map from each picture's numbers as the log line has them, so the PC tool gets the robot's own map from the log.

### 7.4 On the PC

`tools/vision/map-log.cmd <auto log>` ([tools.md](tools.md) section 7): builds the map again from the `MAPF` lines with the same classes, prints the clusters, checks them against the robot's own final `MAPC` lines, and draws the field with the map (grey = floor never looked at; colored cells = evidence; outlines = clusters; the robot's path) to hold against a photo. Any setting of the map or value of the mount can be changed by name for a replay, and `--at <seconds>` gives the map at an earlier moment.

### 7.5 Checks

- **Self test** (`map-log.cmd --selftest`), a made-up field and drive with the robot's pipeline timing, 0.2 to 0.3 deg of noise and a camera 0.3 deg off: a lone pollen within 2.5 in as one element; three touching pollen as one cluster of about three; a pollen that falls onto floor already seen empty; a pollen driven over is gone; a pollen taken while the robot looked away is gone after the next look; yellow 5 in above the floor gives only a "one viewpoint" cluster; with the robot cycling the pipelines as it does with `NECTAR` on, a red nectar is in the red map within 2.5 in and the blue map is empty; the map from the log lines equals the map built directly; and a mount or setting value changed by name takes effect while an unknown name is reported.
- **Real motion** (the turning and driving tests of the calibration runs of 2026-12-06 01:11 and 01:24, one pollen at (0, 48), 1552 pictures read the first time they reached the hub, speeds to 46 in/s, turns to 165 deg/s). Distance of the placed pollen from where the standing robot placed it, median / 9 in 10 within, and in brackets the same without the pose at the picture's time:

  | Robot | With the pose at the picture | Without |
  |---|---|---|
  | standing | 0.31 / 1.15 in | |
  | turning 20 to 60 deg/s | 0.45 / 1.29 in | 2.19 / 4.00 in |
  | turning 60 to 120 deg/s | 0.55 / 1.48 in | 2.87 / 5.58 in |
  | turning over 120 deg/s | 0.58 / 1.09 in | 5.38 / 6.40 in |
  | driving 10 to 20 in/s | 0.71 / 1.63 in | 1.36 / 2.21 in |
  | driving over 20 in/s (pollen at 56 in) | 1.84 / 3.29 in | 3.25 / 5.24 in |

  The reported age is right within about 1 ms (best extra delay -1 to +2 ms). What is left after it: 0.30 deg of bearing at 50 to 120 deg/s, 0.46 to 0.61 deg at 120 to 200 deg/s (3 to 4.5 ms: `sigmaTimeSec` 0.005), 0.37 to 0.5 deg of pitch while turning (`sigmaPitchDeg` 0.7). The same pictures read a second time were 0.9 to 1.0 deg off in bearing (0.44 the first time): the reason for "a picture is used once" (section 7.3). The "53 ms" the fit tool printed for the later runs came from three pollen in view (the turning test then logged the camera's first blob, which changes from one pollen to another; it now logs the blob nearest the prediction, [support-opmodes.md](support-opmodes.md) section 1.3): not a measurement.
- **Range** (the standing looks of the four calibration runs, the fitted mount): a pollen is placed within 0.4 in out to 50 in, 1.8 in too far at 50 to 58 in and 3.1 in too far at 58 to 70 in. A repeatable pattern of 0.4 deg in ty is left that neither a simple lens distortion nor the blob's shape explains (81 looks). Mapping it needs pollen at more known points across the picture.
- **Real blobs:** the calibration run of 2026-12-06 01:36 (30 looks, robot standing) fed in as pictures gives exactly three clusters of one element each, at (0.0, 48.0), (23.0, 59.9) and (32.9, 36.0), for pollen at (0, 48), (23.9, 59.1) and about (36, 36) (the last placed by eye and seen only from 50 in or more).

### 7.6 Open

- The mapper itself ran in the autos of 2026-12-08 and 2026-12-10, and its output has not been examined (use `map-log.cmd`, section 7). The pose at the picture is checked on real turning and driving (section 7.5), but with one pollen and the calibration opmode's 8 ms loop; an auto loops at about 20 ms, so its pose history is coarser. What makes the 1.8 in while driving fast is not found (the pitch of a robot speeding up or braking is one candidate, not checked).
- Far pollen is placed 2 to 3 in too far beyond 50 in (section 7.5); the map only confirms a cluster from sightings within about 58 in, and a nearer look corrects it.
- Whether the camera sees parts of the robot or elements in its own intake (they would be mapped just ahead of the robot; the PC tool notes blobs that sit at one place in the picture).
- The cost in loop time of the camera's polling thread and of the mapper (read `floor_map` and the loop times of the first run).
- Nectar is not mapped for now. If it is wanted later: one look in 1.2 s is too few to confirm a nectar the robot drives past; the size of a lone nectar's blob is not measured; what the red pipeline does with pollen. One pipeline that finds all three colors (a Python pipeline on the camera) would remove the switching.
- Every number of section 7.2 is a first guess, except the size of a lone pollen's blob and the doubts in time, pitch and bearing (checked in section 7.5).
