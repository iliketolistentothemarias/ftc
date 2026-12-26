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
| Dec 8 | Programming | Autonomous prototype | ✅ Written and simulated. Field positions come from the official drawings. Needs the launcher tuned (Test 12) |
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
| Launcher motor (5203 with the 1:1 conversion kit) | 1 | Flywheel that launches POLLEN into the HIVE, out over the **back** of the robot | `launcher` | Optional* |
| "Windmill" continuous-rotation servo | 1 | Feeds balls into the launcher, but only while it's up to speed | `windmillServo` | Optional* |
| Limelight 3A camera | 1 | Sees the HIVE's AprilTags to aim. Mount it **facing the back, tilted up about 40°** | `limelight` | Optional* |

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
| **Limelight 3A** | Sees the HIVE tags: helps the autopilot aim, and shows which CELL is up | On our list. It's the only camera the rules allow (R702). **Without it**, the robot aims with odometry and counts balls to guess when the HIVE TIPS. It works, but scores less |
| Odometry pack (2 pods + Pinpoint computer, 3203-3110-0002) | Knows where the robot is much better than the wheel encoders | On our list. Plug **both pods into the Pinpoint**, and the Pinpoint into an **I2C port** on the Control Hub (not I2C 0) |
| **Ball sensor** (color or distance) | Counts balls going in and stops the intake at 4 (rule G407). Without it, the driver has to count | **Worth buying.** A distance or REV color sensor inside the intake, named `ballSensor`. The code already uses it |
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
No drivers touch anything. The robot makes its own plan and **makes a new one after every step**. When everything works, it looks like this:

| About | What the robot does | Points |
|---|---|---|
| 0-3 s | Drives off the wall while the launcher spins up, and launches 3 POLLEN into the upward CELL. With the 3 NECTAR already in there, the HIVE **TIPS** | **LEAVE: 3, TIP: 20** |
| 3-5 s | Picks up 3 POLLEN from our GARDEN | |
| 5-11 s | Drives to the other side, where the raised CELL is now, and launches 4 | |
| 11-18 s | Takes 4 POLLEN out of the bottom of the far FLOWER and launches them: the second **TIP** | **TIP: 20** |
| 18-28 s | If one missed: gets 4 more from the side FLOWER and finishes the TIP. If not, it just loads up for TeleOp | |
| by 30 s | Drives into our LOADING ZONE | **PARK: 5** |

That is **48 points**. A third TIP would need 19 balls, and one robot can only reach 15. Balls that are left in a CELL score nothing in Auto (they count at the end of the match).

**Before the match (during INIT)**, the drive coach sets these on gamepad 1. The screen shows what's selected:

| Button | Option |
|---|---|
| Dpad up / down | Start position. **1:** front on the audience wall, behind our raised CELL (faster). **2:** front on the drivers' wall |
| Dpad left / right | Wait 0-15 s before moving, so we don't crash into our partner |
| X | Which POLLEN to collect: everything, not the side FLOWER, not the far FLOWER, or only our pre-loads. Agree on this with your partner |
| Y | Park on / off |

There is also a backup, **`Simple Auto - LEAVE only`**: it drives 24 in straight forward and stops. It works for both alliances with no camera, launcher or measured field positions.

INIT also shows **"Hive tags seen"**, which is a quick check that the camera works before the match starts.

### TeleOp (2:00): `RED TeleOp - BIOBUZZ` or `BLUE TeleOp - BIOBUZZ`
- The Auto automatically picks the matching TeleOp.
- The robot remembers its position from Auto.
- It starts with the **AUTOPILOT ON**: the driver drives, and the robot does the rest.
- **The launcher spins up by itself after START.** Keep hands and faces away, or press **X** first.

**Autopilot ON: driver (gamepad 1)**

| Control | What it does |
|---|---|
| **Left stick** | Drive. Up = away from you, whichever way the robot faces. The intake is always on and points where you drive, so just drive over POLLEN |
| **Let go of the stick near the HIVE** | It moves to a good spot if needed, aims, and launches until it is empty |
| Drive toward a FLOWER | It lines itself up. Keep pushing until the POLLEN is in |
| A (hold) | Drives to the best launch spot and launches |
| B (hold) | Drives to the LOADING ZONE and PARKS |
| Right stick | Turn by hand. This always wins |
| **Left bumper (hold)** | Intake off. **No ball sensor? Hold this when you have 4** (rule G407) |
| Left trigger / right bumper (hold) | Spit balls out / slow mode |
| Dpad left | "The other CELL is up", if the robot got it wrong |
| Back / Share | Reset "forward". Point the robot straight away from you first |
| **X** | **Autopilot off / on** |

**Autopilot OFF: driver (gamepad 1).** The same as our first test program: left stick drives, right stick turns, triggers run the intake, right bumper is slow. Y switches to field-centric. Hold the left bumper to aim at the HIVE. Hold A to chase POLLEN (only with the camera facing the front).

**Operator (gamepad 2), only needed to help out**

| Control | What it does |
|---|---|
| Right bumper (hold) | Launch by hand. It still waits until the launcher is up to speed |
| Dpad up / down | Autopilot on: shots 1% faster / slower. Off: launcher ±100 rpm |
| A | Launcher on / off (autopilot off) |
| X | "The other CELL is up" |
| Triggers | Intake in / out |

**Buzzes:** 3 short = the HIVE TIPPED, go to the other side. 2 short = 1:00 left, FLOWER scoring opens. Long = go PARK now (hold B).

**If Auto did not run before TeleOp,** the screen asks where the robot stands. Put it **exactly** there and choose the spot with dpad up / down. The autopilot aims from that position.

### The robot's "brain", in plain words
It is **not a chatbot (LLM)**. An LLM needs far more memory than the Control Hub's 1 GB, it takes seconds to answer, and there is no internet in a match. This runs on the hub, thinks many moves ahead, and gives the same answer every time:

| Part | File | What it does |
|---|---|---|
| Eyes | `vision/Vision.java` | The Limelight sees the HIVE's AprilTags |
| Which CELL is up? | `brain/HiveTracker.java` | Combines tags it sees, tags that disappear, and counting balls |
| Can I score from here? | `brain/ShotPlanner.java` | Calculates the ball's flight, with air drag and the robot's own movement: direction, launcher speed, and the **chance** it goes in |
| Aim and fire | `brain/AutoLauncher.java` | Only feeds when the chance is good, the aim is right, the wheel is at speed and the HIVE is not tipping |
| What next? | `brain/Brain.java` | Tries **every** order of launching, collecting and parking that fits in the time left, and picks the most points |
| Drive | `brain/Navigator.java` | As fast as the wheels can go, and around the HIVE frame |

### What the simulator says
These are **simulated** matches with small random errors (crooked start, uneven shots, a slightly wrong camera angle). The real robot will do worse until it is tuned.

| | Old code | This code |
|---|---|---|
| Auto | 3 points | **46.5 points** on average (80 matches). 2 TIPS in 74 of 80 |
| Auto, no camera | | 1.5 TIPS |
| Auto, FLOWERS already empty | | 1 TIP |
| TeleOp, pretend driver using only the left stick, then B to PARK | | **about 5 TIPS** |

Known weak spot: with no ball sensor, a ball that missed can roll in front of the intake and become a 5th ball.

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
│   ├── Field.java           ← sizes and places from the official field drawings
│   └── FieldPoses.java      ← where Auto starts, collects and parks
│
├── brain/                   ← the autopilot (see section 5)
│   ├── Autopilot.java       ← ties these together
│   ├── Brain.java           ← what to do next
│   ├── HiveTracker.java     ← which CELL is up
│   ├── ShotPlanner.java     ← how to hit it
│   ├── AutoLauncher.java    ← aim and launch
│   └── Navigator.java       ← fast driving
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
│   ├── AutoActions.java     ← the building blocks: fastDrive, launchFrom, collectFrom, waitForTip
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
auto.launchFrom(spot, 4);                     // drive there while aiming, launch 4
auto.collectFrom(flower, 4);                  // line up, intake on, room for 4
auto.fastDrive("PARK", pilot.brain.park(), 5); // time limit in seconds
```
You normally don't need to: change `FieldPoses.java`, or choose the options during INIT.

### Run the simulator (no robot needed)
It runs the real code against a pretend robot, field and HIVE, in about a minute. Do this after every code change:
```bash
./gradlew :TeamCode:testDebugUnitTest
```
It plays 80 full Autos and 24 full TeleOps. It checks that every program starts and stops cleanly, the robot PARKS, stays off the center line, never launches while the HIVE tips, and never takes a 5th ball when it has a ball sensor. It also tries a missing camera, empty FLOWERS, a partner that TIPS our HIVE, and a Pinpoint cable falling out.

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
| **06: Launcher** | on a box | The launcher speeds up and holds its speed, and the windmill feeds | `REVERSE_FLYWHEEL`, `REVERSE_FEEDER` |
| **07: Camera** | on the floor | Sees POLLEN and the HIVE tags | See the Limelight setup below |
| **08: Hive Aim** | near the HIVE, back toward it | Hold A: turns to the upward CELL | `AIM_TURN_KP`, `AIM_TX_OFFSET_DEG` |
| **09: Collect Pollen** | balls on the floor, **camera facing the front** (skip it otherwise) | Finds and picks up balls. **Count them yourself:** never more than the screen says | `CHASE_STOP_AREA`, `REACH_SIDE_BALLS` |
| **10: Auto Steps** | on the field | Runs the Auto moves one at a time: each FLOWER, the GARDEN, launch, PARK | `FLOWER_DOCK_IN`, `GARDEN`, `FLOWER_SECONDS` |
| **11: Dashboard Control** | clear space | Move the robot from the laptop (see below) | |
| **12: Shot Tuning** | on the field, at Start 1 red | **The most important one.** Hold A: it aims and launches. Too short / too long: dpad up / down | Copy `LAUNCH_SPEED_SHARE` into `RobotConfig.java` |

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
- Mount it on the robot facing the **back** (the launcher side) and tilted **up about 40°**, because the HIVE tags are on the **bottom** of the CELLs. Mounted another way? Change `CAMERA_FACES_BACK`, `CAMERA_TILT_DEG`, `CAMERA_HEIGHT_IN` and `CAMERA_FORWARD_IN`.

### Before the first full Auto
Do these in order. The autopilot in TeleOp needs steps 1-3 too.
- [ ] **1. Odometry.** Test 03 is right: push the robot 48 in and it says 48. Aiming depends on this.
- [ ] **2. Measure the launcher.** `LAUNCH_ANGLE_DEG` (how steep the ball leaves), `LAUNCH_HEIGHT_IN` and `LAUNCH_EXIT_FROM_CENTER_IN` are **our best guess** from photos and other teams' numbers. Film a shot from the side.
- [ ] **3. Test 12.** Launch from about 45, 55 and 65 in and set `LAUNCH_SPEED_SHARE`. Wear safety glasses.
- [ ] **4. Camera tilt.** Test 12 also shows what `CAMERA_TILT_DEG` should be. Copy it, then you can set `CAMERA_CORRECTS_POSITION = true`.
- [ ] **5. Test 10.** Check that the intake really pulls POLLEN out of the FLOWERS and how far away the robot must stand (`FLOWER_DOCK_IN`). Do red, then blue.
- [ ] **6. Full Auto, slowly.** Set `TOP_SPEED = 30` first. Raise it to 60 when it drives cleanly.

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
| Shots land short late in the day | Battery is low | Swap in the spare battery. During a match: gamepad 2 dpad up |
| The autopilot aims at the wrong CELL | It missed a TIP | Driver dpad left, or operator X |
| Everything it does is shifted to one side | It started in the wrong spot, or a wheel slipped | Start exactly on the spot. In a match: X (autopilot off) |
| It drives past its target or the wheels slip | Too fast for the floor | Lower `TOP_SPEED`, `SPEED_UP` and `SLOW_DOWN` |
| Pollen chase turns *away* from the ball | Camera is mounted upside down | Set `CAMERA_UPSIDE_DOWN = true` |
| "Hive tags seen: none" | Camera can't see under the CELL | Tilt the camera up more. Check pipeline 0 is AprilTag |
| Field-centric driving feels rotated | Heading is off | Point the robot straight away from you and press **Back** |
| Robot dies mid-match | Static shock (ESD) or a loose battery cable | Grounding strap, and secure the battery connector |

---

## 9. Game rules the code follows
- **G402:** in Auto, every drive stays on our side of the center line.
- **G407 (4 balls at most):** in Auto, it only collects what it has room for. With a ball sensor, the intake stops at 4. **Without one, the drivers have to count in TeleOp** (hold the left bumper at 4), and a stray ball can fool it in Auto.
- **G304:** Auto starts touching the wall with exactly 4 POLLEN.
- **G403:** the robot stops completely at the end of Auto.
- **G417:** it only launches at the **upward** CELL, and stops while the HIVE is tipping.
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
- **Facts and measurements** (no code) for the launcher and strategy came from the [goBILDA StarterBot guide](https://www.gobilda.com/ftc-starterbot-with-mecanum-wheels-resource-guide-2026-2027/), [Crossbotics' StarterBot notes](https://github.com/crossbotics/ftc-helper-lib/blob/main/docs/guides/starter-bots.md), [Team 38063](https://github.com/XrxcGH/FTC_2026_2027_Team38063), [biobuzz-shooter](https://github.com/kleongf/biobuzz-shooter), [biobuzz-robot-2026](https://github.com/LILRINO71/biobuzz-robot-2026) and [hive-shot-planner](https://github.com/Raptoria25068/hive-shot-planner).
- The **project template** is the official [FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController) v12.0 (`README-FTC-SDK.md`).

---

Author: [Aarav Shah](https://github.com/aarav-shah2010) (`aarav-shah2010`)
