# BIOBUZZ Robot Code (FTC 2026-27)

This is the code for our BIOBUZZ robot. It is built for the robot the building team chose: the **goBILDA FTC StarterBot with Mecanum Wheels** on the **Strafer chassis**.

The repo is a complete Android Studio project on **FTC SDK 12.0**. To put it on the robot, see [Upload the code](#upload-the-code).

> **Status:** everything is written, it builds, and every program passes in a **simulator** on a laptop (full RED and BLUE autonomous included). It has **not run on the real robot yet**. The simulator proves the logic, not the tuning, so follow [First robot day](#7-first-robot-day-checklist) before trusting it.

---

## Contents
1. [Where we are vs. our deadlines](#1-where-we-are-vs-our-deadlines)
2. [The robot this code expects](#2-the-robot-this-code-expects)
3. [Parts list check (for the building team)](#3-parts-list-check-for-the-building-team)
4. [Wiring and robot configuration](#4-wiring-and-robot-configuration)
5. [What the robot does in a match](#5-what-the-robot-does-in-a-match)
6. [How the code is organized](#6-how-the-code-is-organized)
7. [First robot day checklist](#7-first-robot-day-checklist)
8. [When something goes wrong](#8-when-something-goes-wrong)
9. [Game rules the code follows](#9-game-rules-the-code-follows)
10. [Practice before the robot exists](#10-practice-before-the-robot-exists)
11. [Credits](#11-credits)

---

## 1. Where we are vs. our deadlines

| Deadline | Team | What | Status |
|---|---|---|---|
| Dec 1 | Programming | Odometry tick system | ✅ Written and simulated: Pinpoint + 2 pods, with the wheel encoders as backup. Needs measuring on the robot (Test 03) |
| Dec 8 | Programming | Autonomous prototype | ✅ Written and simulated. Needs real field positions and launcher speed |
| Dec 15 | Building | Full CAD model in Onshape | In progress (Building). **If the design moves away from the StarterBot, tell Programming** (see section 2) |
| — | Both | Review the vision code from GitHub | ✅ Done. The pollen camera code is built in (section 11) |

---

## 2. The robot this code expects

The drive and intake names and directions are the ones from our first test program ("Mecanum Drive"), so **the robot configuration that already works needs no changes.** The launcher names and speed come from goBILDA's StarterBot example code.

| Part | How many | What it does | Config name | Needed? |
|---|---|---|---|---|
| 5203 312 rpm motor + 104 mm mecanum wheel | 4 | Drives and strafes. The motor encoders are the **backup odometry** | `frontLeft`, `frontRight`, `backLeft`, `backRight` | **Required** |
| Control Hub built-in IMU (gyro) | 1 | Tells the robot which way it's facing | `imu` | **Required** |
| goBILDA Pinpoint computer + 2 odometry pods | 1 | The **main odometry**: tracks the position on the field | `pinpoint` | Optional* |
| Intake motor | 1 | Spins the Gecko-wheel intake | `intake` | Optional* |
| Continuous-rotation servos on the intake | 2 | Spin with the intake motor | `leftIntake`, `rightIntake` | Optional* |
| Launcher motor (5203 with the 1:1 conversion kit) | 1 | Flywheel that launches POLLEN into the HIVE | `launcher` | Optional* |
| "Windmill" continuous-rotation servo | 1 | Feeds balls into the launcher, but only while it's up to speed | `windmillServo` | Optional* |
| Limelight 3A camera | 1 | Finds POLLEN on the floor and aims at the HIVE | `limelight` | Optional* |

\*If an optional part is missing, the code still runs. The Driver Station shows **"NOT FOUND in config: ..."** so you know what's missing. For example, you can test driving before the launcher is built.

**If the CAD design changes** (for example a second launcher motor or a different feeder), the code may need to change too:
- A second launcher motor is already supported. Name it `launcher2`.
- Anything else: tell Programming, and they'll update `RobotConfig.java` and the matching file in `subsystems/`.

---

## 3. Parts list check (for the building team)

These are the items that matter for the code, checked against our parts list and the advice from the other team.

| Item | Why the code needs it | Verdict |
|---|---|---|
| **REV Control Hub** | It runs the code | **Must buy.** The StarterBot kit has no electronics |
| **REV Expansion Hub** | The robot has **6 motors** (4 drive, intake, launcher), but a Control Hub only has 4 motor ports | **Must buy.** The other team was right |
| FTC Starter Kit 2026-27 + Strafer chassis | The robot itself. We get the $674.99 team price on the starter kit | **Must buy.** Already on the list |
| Spare 12 V battery | A battery runs down over a few matches, and a weak battery makes the launcher shoot short | Strongly recommended |
| Grounding strap | Static shocks (ESD) can turn the robot off in the middle of a match | Recommended, cheap |
| **Limelight 3A** | Pollen hunting in Auto, pollen assist and HIVE aim in TeleOp | On our list. It's the only camera the rules allow (R702). **Without it**, Auto still scores by aiming with odometry and skips the pollen hunt |
| Odometry pack (2 pods + Pinpoint computer, 3203-3110-0002) | Knows where the robot is much better than the wheel encoders | On our list. Plug **both pods into the Pinpoint**, and the Pinpoint into an **I2C port** on the Control Hub (not I2C 0) |
| **Ball sensor** (color or distance) | The robot can't count balls, so it guesses on the safe side and picks up fewer than it could | Idea for later. Not on our list |
| Black Friday timing | — | Doesn't affect the code. Buy the hubs whenever the budget says |

---

## 4. Wiring and robot configuration

### Suggested wiring
You can use any ports, as long as the **names** in the configuration match.

| Hub | Port | Device | Config name |
|---|---|---|---|
| Control Hub | Motor 0 | Front left drive | `frontLeft` |
| Control Hub | Motor 1 | Back left drive | `backLeft` |
| Control Hub | Motor 2 | Front right drive | `frontRight` |
| Control Hub | Motor 3 | Back right drive | `backRight` |
| Expansion Hub | Motor 0 | Launcher | `launcher` |
| Expansion Hub | Motor 1 | Intake | `intake` |
| Control Hub | Servo 0 | Windmill feeder | `windmillServo` (Continuous Rotation Servo) |
| Control Hub | Servo 1 | Left intake servo | `leftIntake` (Continuous Rotation Servo) |
| Control Hub | Servo 2 | Right intake servo | `rightIntake` (Continuous Rotation Servo) |
| Control Hub | USB 3.0 (blue) | Limelight 3A | `limelight` |
| Control Hub | I2C 0 (built in) | IMU | `imu` |
| Control Hub | I2C 1 | Pinpoint. Forward pod in its **X** port, sideways pod in its **Y** port | `pinpoint` (goBILDA Pinpoint Odometry Computer) |

**Wiring tips:**
- **Encoder cables:** each motor's encoder cable goes into the encoder port **right next to that motor's power port**. If they're swapped, the launcher speed and the odometry will be wrong.
- **Servo mode:** the goBILDA 2000 Series *Dual Mode* servos must be set to **continuous rotation** mode with the Servo Programmer that comes in the kit. If you skip this, the windmill and intake servos will only turn part way and stop.
- **Expansion Hub cable:** connect it to the Control Hub with the RS485 cable, and give it its own power from the Control Hub.

### Making the configuration (Driver Station)
1. On the Driver Station, open the menu (⋮), choose **Configure Robot**, then **New**.
2. Add every device in the table above, using the **exact** names. Pick "Continuous Rotation Servo" for the 3 servos and "Limelight3A" for the camera. If your configuration already drives the robot, just add what's missing.
3. Save the configuration and activate it.
4. Rule R705: the Control Hub must be named `<team number>-RC` and the Driver Station `<team number>-DS`.

---

## 5. What the robot does in a match

### Autonomous (30 s): `RED Auto - BIOBUZZ` or `BLUE Auto - BIOBUZZ`
No drivers touch anything. The robot does this by itself:

| # | What the robot does | Points |
|---|---|---|
| 1 | Drives off the wall to the launch spot while the launcher spins up | **LEAVE: 3** |
| 2 | Turns to face our HIVE's **upward CELL**. The camera reads the AprilTags under it (red 30-37, blue 38-45). Without the camera, it uses odometry | |
| 3 | Launches the **4 pre-loaded POLLEN** | **2 each** in the CELL, **20 per HIVE TIP** |
| 4 | *(only with the camera)* Drives to the search spot, finds POLLEN, and picks up to 4 | |
| 5 | Comes back, aims, and launches again. Repeats 4-5 while there is time | 2 each / 20 per TIP |
| 6 | At **25 s**, it always stops and drives into our LOADING ZONE | **PARK: 5**, which helps earn the SWARM ranking point |

**Before the match (during INIT)**, the drive coach sets these on gamepad 1. The screen shows what's selected:

| Button | Option |
|---|---|
| Dpad up / down | Start position (1 = near our HIVE, 2 = audience side) |
| Dpad left / right | Wait 0-15 s before moving, so we don't crash into our partner |
| X | Collect more POLLEN on / off |
| Y | Park on / off |

There is also a backup, **`Simple Auto - LEAVE only`**: it drives 24 in straight forward and stops. It works for both alliances with no camera, launcher or measured field positions.

INIT also shows **"Hive tags seen"**, which is a quick check that the camera works before the match starts.

### TeleOp (2:00): `RED TeleOp - BIOBUZZ` or `BLUE TeleOp - BIOBUZZ`
- The Auto automatically picks the matching TeleOp.
- The robot remembers its position from Auto.
- Driving, slow mode and the intake work **exactly like our first test program**. Press **Y** for field-centric driving: pushing the stick away from you then always moves the robot away from you, whichever way it faces.

**Driver (gamepad 1)**

| Control | What it does |
|---|---|
| Left stick | Drive / strafe |
| Right stick (left/right) | Turn |
| Right trigger / left trigger | Intake in / out |
| Right bumper (hold) | Slow mode, for lining up |
| **A (hold)** | **Pollen assist:** the camera drives to the best pile of POLLEN and runs the intake. Touch a stick to take control back |
| **Left bumper (hold)** | **HIVE aim:** the camera turns the robot toward the upward CELL while you strafe. A short buzz means it's lined up |
| Back / Share | Reset "forward". Point the robot straight away from you first |
| Y | Switch between robot-centric (the default) and field-centric driving |

**Operator (gamepad 2)**

| Control | What it does |
|---|---|
| Right trigger | Intake in |
| Left trigger | Intake out (spit) |
| A | Launcher on / off (keep it spinning to save time) |
| **Right bumper (hold)** | **Launch.** The windmill only feeds when the launcher is up to speed |
| Dpad up / down | Launcher speed ±100 rpm, for tuning |

**Buzzes:** both controllers buzz at **1:00 left**, when FLOWER scoring opens and NECTAR is allowed into FLOWERS, and again at **0:20 left**, which means go PARK.

---

## 6. How the code is organized

Every OpMode does the same thing about 50+ times a second:
1. Read all sensors (one fast "bulk read").
2. Update the robot's position (odometry).
3. Decide what to do.
4. Set the motors.

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
│
├── config/                  ← CHANGE NUMBERS HERE, not in the other files
│   ├── RobotConfig.java     ← THE settings file: names, directions, speeds, sizes
│   └── FieldPoses.java      ← where Auto drives (start, launch, search, park)
│
├── subsystems/              ← one file per part of the robot
│   ├── MecanumDrive.java    ← the 4 wheels
│   ├── Intake.java          ← intake motor + 2 intake servos
│   └── Launcher.java        ← launcher motor + windmill feeder
│
├── odometry/                ← where is the robot on the field?
│   ├── Odometry.java        ← picks the best source, switches to the backup if it fails
│   ├── PinpointOdometry.java ← goBILDA Pinpoint + 2 pods (main)
│   └── WheelOdometry.java   ← drive motor ticks + gyro (backup)
│
├── vision/
│   ├── Vision.java          ← the Limelight: pollen finder + HIVE AprilTags
│   └── PollenTracker.java   ← picks which POLLEN to drive to
│
├── control/                 ← the math that decides motor power
│   ├── PoseController.java  ← "drive to this spot on the field"
│   ├── Assist.java          ← camera steering (chase pollen, aim at HIVE)
│   └── PodCalibrator.java   ← works out where the odometry pods are mounted
│
├── auto/
│   ├── AutoActions.java     ← the building blocks: driveTo, aimAtHive, launch, collectPollen
│   └── AutoMenu.java        ← the choices during INIT
│
├── dashboard/               ← the live page on the laptop (see section 7)
│   ├── PartsCheck.java      ← compares the robot configuration with what the code needs
│   ├── Dashboard.java       ← remembers what the robot is doing
│   ├── DashboardServer.java ← adds the page to the hub's web server
│   └── RemoteControls.java  ← the page's buttons, with the safety stops
│
├── opmodes/                 ← the match programs
│   ├── AutoRed / AutoBlue       (both run BioBuzzAuto.java: start reading at runAuto())
│   ├── AutoSimpleLeave          (the backup Auto)
│   └── TeleOpRed / TeleOpBlue   (both run BioBuzzTeleOp.java)
│
├── tests/                   ← one test program per robot part (see section 7)
└── util/                    ← small helpers

TeamCode/src/main/assets/dashboard.html  ← the dashboard page itself
TeamCode/src/test/           ← the robot simulator (runs on a laptop)
limelight/model/             ← the pollen-detecting neural network to upload to the Limelight
```

### Odometry, in plain words
- Two small free-spinning wheels (**pods**) touch the floor. One measures forward, one measures sideways. Each counts **ticks** as it turns.
- The **Pinpoint** computer adds up the ticks together with its gyro, and tells the code the robot's position: x, y and heading.
- **Backup:** if the Pinpoint is missing or its cable falls out, the code switches to the drive motors' ticks in the same loop. On the 312 rpm motor, 537.7 ticks is one full wheel turn, which is 13 inches of travel.

### Writing your own Auto
An Auto is a list of steps, and each step waits until it is finished:
```java
auto.driveTo("launch spot", launchSpot, 0.75, 4.0);   // where, max power, time limit (s)
auto.aimAtHive(launchSpot);
auto.launch(4);
auto.driveTo("PARK", parkSpot, 0.75, 5.0);
```

### Run the simulator (no robot needed)
It runs the real code against a pretend robot, in about 30 seconds. Do this after every code change:
```bash
./gradlew :TeamCode:testDebugUnitTest
```
It checks that every program starts and stops cleanly, RED and BLUE Auto launch and park correctly, the robot never holds more than 4 balls or goes near the center line, and Auto survives a missing camera or a Pinpoint cable falling out.

### Field coordinates (used in `FieldPoses.java`)
- Measured in inches from the **center of the field**.
- **x** goes to the right as seen from the audience. Red's half is negative, blue's is positive.
- **y** goes away from the audience.
- Heading **0°** faces +x. Turning counter-clockwise is positive.
- Positions are written for **red only**. Blue's are worked out automatically.

---

## 7. First robot day checklist

### Upload the code
**With a cable (best):**
1. Turn the robot on. Plug a USB-C **data** cable from the laptop into the Control Hub's **USB-C** port. The USB-A ports don't work for this.
2. Open the project in Android Studio. Next to the green ▶ at the top, pick **TeamCode** and the **REV Control Hub**.
3. Press ▶ and wait for "Launch succeeded".

**Or with Wi-Fi and a browser:**
1. Join the hub's Wi-Fi (`39734-RC`) and open `http://192.168.43.1:8080`, then click **Manage**.
2. Under **Update Robot Controller App**, choose `TeamCode-debug.apk` (from `TeamCode/build/outputs/apk/debug/`) and click **Update** (it may say "Update & Reboot").
3. Stay on that Wi-Fi until the page says it is finished. The hub restarts its app.

Then on the Driver Hub, the new programs show up: **Tests** (right-hand list) and **BIOBUZZ** (both lists).

### Run the tests in this order
All of them are in the TeleOp list, group **Tests**. Each one shows its buttons on the screen.

| Test | Robot | What to check | If it's wrong |
|---|---|---|---|
| **00: Robot Check** | anywhere | Every part says OK. Run this before every match too | Fix the name in Configure Robot, or the cable |
| **01: What's Connected** | on a box | Lists every device. Spin one motor at a time | |
| **02: Drive Motors** | on a box | X / Y / A / B each spin the right wheel, **forward**, ticks go **up** | Flip that wheel's `REVERSE_...` |
| **03: Odometry** | on the floor | Push forward: x up. Push left: y up. Press X to measure the pods (it spins!) and copy the 2 numbers | Flip `REVERSE_FORWARD_POD` / `REVERSE_STRAFE_POD` |
| **04: Auto Driving** | 5 ft of space | Drives 48 in, turns, makes a square, and ends on its tape mark | Lower `MOVE_KP` / `TURN_KP` if it shakes |
| **05: Intake** | on a box | Everything pulls balls **in** | Flip `REVERSE_INTAKE...` |
| **06: Launcher** | aimed at a CELL | Change the speed until shots land, copy it to `LAUNCH_RPM` | |
| **07: Camera** | on the floor | Sees POLLEN and the HIVE tags | See the Limelight setup below |
| **08: Hive Aim** | near the HIVE | Hold A: turns to the upward CELL | `AIM_TURN_KP`, `AIM_TX_OFFSET_DEG` |
| **09: Collect Pollen** | balls on the floor | Finds and picks up balls. **Count them yourself:** never more than the screen says | `CHASE_STOP_AREA`, `REACH_SIDE_BALLS` |
| **10: Auto Steps** | on the field | Runs the real Auto one step at a time | Fix `FieldPoses.java` |
| **11: Dashboard Control** | clear space | Move the robot from the laptop (see below) | |

### Watch the robot live on a laptop
1. Join the hub's Wi-Fi (`39734-RC`). The laptop has no internet while it is on this Wi-Fi.
2. Open **`http://192.168.43.1:8080/dashboard`**.
3. Start any program on the Driver Hub.

You see the robot and its path on a field map, the camera, speed, heading, launcher rpm, wheel power and ticks, odometry status, battery, and a list of what happened. **Save as CSV** keeps the numbers.

**To move the robot from the laptop,** start **Test 11: Dashboard Control**, then tick **Turn on** in the page. You can drive (W A S D, Q and E turn), run the intake and launcher, aim at the HIVE, chase POLLEN, or click the map and hold **Drive there**.
- **Buttons grey?** Press INIT **and then START (▶)** on the Driver Hub.
- First tell it where it is: click its spot on the map, then press **Robot is here**.
- Moving is **hold to run**. Let go, close the page or lose the Wi-Fi, and the robot stops in under half a second. It never starts again by itself.
- Somebody must stand at the Driver Hub, ready to press **STOP**. The page can't replace that.
- In every other program, the page can only watch.
- **Practice only.** In a match, only the Driver Station may be connected to the robot, so close the page and leave the hub's Wi-Fi.

**Parts missing?** The **Parts** box says what to change in *Configure Robot* for each one (not added, wrong type, or wrong name). Skip parts that aren't built yet.

**Colors:** under the video, the page names the color inside the circle and the main colors in the picture. This is to check the camera by eye. The robot itself finds POLLEN with the detector in pipeline 2. Dark picture? Colors read as black or brown, so raise the exposure for the test.

**Camera picture:** in Test 11, pick **Color** (pipeline 9) or **AprilTags** (pipeline 0, black and white) under the video. The robot chooses the pipeline, so a choice made on the Limelight's own page is replaced when a program starts. *Aim at HIVE* and *Chase POLLEN* are paused in Color. Too dark? Use **Brightness**.

**Ball test:** in Test 11 (INIT is enough), turn on the switch under the video and hold up a ball. It picks the **Color** picture for you. Pick its color, or **Any bright color**. The page draws a green circle around it and says what color it is and where. Not found? Put the ball in the white circle and press **Learn color in circle**. It only looks and never moves the robot, and it works in INIT too. It doesn't test the pollen detector in the Limelight (use Test 07 for that).

**No video?** The black box says why. The Limelight needs about 20 seconds to start after it gets power. *Configure Robot* shows an address like `172.29.0.29`: that is the hub's end of the cable, and it's fine. The camera itself is at `172.29.0.1`, and the page asks it for video on port 5800 (`CAMERA_VIDEO_PORT`).

**Try the page without a robot:**
```bash
./gradlew :TeamCode:dashboardDemo
```
Then open `http://localhost:8090/dashboard`. Add `--args=auto` to watch the RED Auto.

**Limelight setup (once):** plug it into a laptop and open `http://limelight.local:5801`.
- **Pipeline 0:** AprilTag, family 36h11.
- **Pipeline 2:** Neural Detector. Upload the 2 files from `limelight/model/`. CPU runtime, confidence 0.3, **exposure 2000**, gain 15.
- Mount it tilted **up**, because the HIVE tags are on the **bottom** of the CELLs.

### Before the first full Auto
- [ ] **Measure the field.** The numbers in `FieldPoses.java` are **placeholders**. Put the robot at Start 1 on the **red** side, run Test 03, drive to each spot and press **A**. Copy the numbers and set `MEASURED = true`.
- [ ] **Check the blue side.** Compare `Alliance.SYMMETRY` with the field drawings in the manual (Figures 9-4/9-5): `ROTATE` means the field is turned 180°, `MIRROR` means it's a mirror image.
- [ ] Run **Test 10** step by step for red, then blue.
- [ ] **Time the full Auto.** It must be parked before 30 s. If it isn't, lower `AUTO_PARK_DEADLINE_S`.

Until then, use **Simple Auto - LEAVE only**.

---

## 8. When something goes wrong

| Problem | Likely cause | Fix |
|---|---|---|
| `Unable to find a hardware device with name "..."` | The program wants a device that isn't in the active robot configuration | Read the name in quotes. On the Driver Station: ⋮ → Configure Robot → add or rename that device, Save, Activate |
| `No front left drive motor. ...` | None of the motor names look like that wheel | The message lists the names it did find. Rename the right one (`frontLeft`, `left_front_drive`, `FL` and similar all work) |
| "Pinpoint ... FAILED, using wheel encoders" | A pod or Pinpoint cable came loose | Check the cables, then restart the program |
| "NOT FOUND in config: ..." on the screen | A name in the configuration doesn't match | Fix the name on the Driver Station, or in `RobotConfig.java` |
| Robot spins when you push forward | A drive motor is reversed | Run **Test 02** and flip that wheel's `REVERSE_...` |
| Strafing goes diagonal | The front and back motors are swapped | Swap the names, or swap the cables |
| Odometry says it moved but it didn't (or the opposite) | Encoder cable in the wrong port | Each encoder goes next to its own motor's port |
| Launcher speed jumps around / "READY" never shows | Launcher encoder cable not plugged in, or in the wrong port | Check the cable. The speed should hold steady in telemetry |
| Windmill or intake servo only moves a little | Servo is in standard mode | Set it to continuous mode with the goBILDA Servo Programmer |
| Shots land short late in the day | Battery is low | Swap in the spare battery |
| Pollen chase turns *away* from the ball | Camera is mounted upside down | Set `CAMERA_UPSIDE_DOWN = true` |
| "Hive tags seen: none" | Camera can't see under the CELL | Tilt the camera up more. Check pipeline 0 is AprilTag |
| Field-centric driving feels rotated | Heading is off | Point the robot straight away from you and press **Back** |
| Robot dies mid-match | Static shock (ESD) or a loose battery cable | Grounding strap, and secure the battery connector |

---

## 9. Game rules the code follows
- **G402:** in Auto, collecting stops before the robot gets near the center line, so we never go onto the other alliance's side.
- **G407 (4 balls at most):** in Auto, one pickup counts every ball the intake could reach, and it skips piles that could go over 4. There is no ball sensor, so check it with Test 09. In TeleOp, the drivers have to count.
- **G403:** the robot stops completely at the end of Auto.
- **G417:** it only launches at the **upward** CELL. That's the only legal way to TIP the HIVE.
- **R702 / R704:** it uses only the Limelight 3A camera, with no video streaming, and doesn't use FTC Dashboard (banned during matches).

---

## 10. Practice before the robot exists
- **[DSIM](https://www.playdsim.com/biobuzz)** is an online BIOBUZZ driving simulator. Set it up like our robot (mecanum drive, launcher) so drivers can learn the field and try strategies now.
- **The manual:** [BIOBUZZ Competition Manual](https://ftc-resources.firstinspires.org/ftc/game/cm-html). The scoring table is in section 10.5, and the robot rules are in section 12.

---

## 11. Credits
- The **pollen camera model, the pile-picking logic and the Limelight settings** come from [biobuzz-pollen-vision](https://github.com/SASApantheon5193/biobuzz-pollen-vision) by FTC Teams 5193 and 10653 (MIT License, see `LICENSE-pollen-vision`).
- That model was trained on the Roboflow datasets *Biobuzz Pollen* (Junipers Workspace) and *FTC BIOBUZZ Grounded Game Pieces* (Calins Workspace), both CC BY 4.0.
- The **launcher names and settings** match goBILDA's [StarterBot with Mecanum Wheels](https://www.gobilda.com/ftc-starterbot-with-mecanum-wheels-resource-guide-2026-2027/) example code.
- The **project template** is the official [FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController) v12.0 (`README-FTC-SDK.md`).
