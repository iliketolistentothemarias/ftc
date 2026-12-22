# BIOBUZZ Robot Code (FTC 2026-27)

This is the code for our BIOBUZZ robot. It is built for the robot the building team chose: the **goBILDA FTC StarterBot with Mecanum Wheels** on the **Strafer chassis**.

The repo is a complete Android Studio project on **FTC SDK 12.0**. To use it, clone the repo, open the folder in Android Studio, plug in the Control Hub and press **Run**.

> **Status:** the code is written and it compiles. It has **not run on a real robot yet** because we don't have the robot. The day the robot is built, follow [First robot day](#7-first-robot-day-checklist).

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
| Dec 1 | Programming | Odometry tick system | ✅ Written. Needs tuning on the robot (step 5 of the checklist) |
| Dec 8 | Programming | Autonomous prototype | ✅ Written. Needs real field positions and launcher speed |
| Dec 15 | Building | Full CAD model in Onshape | In progress (Building). **If the design moves away from the StarterBot, tell Programming** (see section 2) |
| — | Both | Review the vision code from GitHub | ✅ Done. The pollen camera code is built in (section 11) |

---

## 2. The robot this code expects

The code matches goBILDA's own StarterBot example code: the same device names, motor directions and launcher speed. If you build the StarterBot as designed, **you don't need to change any code to get it moving.**

| Part | How many | What it does | Config name | Needed? |
|---|---|---|---|---|
| 5203 312 rpm motor + 104 mm mecanum wheel | 4 | Drives and strafes. The motor encoders also run the **odometry** | `left_front_drive`, `right_front_drive`, `left_back_drive`, `right_back_drive` | **Required** |
| Control Hub built-in IMU (gyro) | 1 | Tells the robot which way it's facing | `imu` | **Required** |
| Intake motor | 1 | Spins the Gecko-wheel intake | `intake` | Optional* |
| Continuous-rotation servos on the intake | 2 | Spin with the intake motor | `left_intake_servo`, `right_intake_servo` | Optional* |
| Launcher motor (5203 with the 1:1 conversion kit) | 1 | Flywheel that launches POLLEN into the HIVE | `launcher` | Optional* |
| "Windmill" continuous-rotation servo | 1 | Feeds balls into the launcher, but only while it's up to speed | `windmillServo` | Optional* |
| Limelight 3A camera | 1 | Finds POLLEN on the floor and aims at the HIVE | `limelight` | Optional* |

\*If an optional part is missing, the code still runs. The Driver Station shows **"NOT FOUND in config: ..."** so you know what's missing. For example, you can test driving before the launcher is built.

**If the CAD design changes** (for example a second launcher motor, a different feeder, or odometry pods), the code may need to change too:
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
| **Limelight 3A** | Pollen hunting in Auto, pollen assist and HIVE aim in TeleOp | Optional. It's the only camera the rules allow (R702), but goBILDA listed it as **out of stock**. **Without it**, Auto still scores by aiming with odometry and skips the pollen hunt |
| Odometry pods (2) | More accurate odometry than the wheel encoders | Optional upgrade. Plug them into the 2 free motor-encoder ports on the Expansion Hub and change one setting. *The code doesn't support goBILDA's Pinpoint computer yet, so plug the pods straight into the hub* |
| Black Friday timing | — | Doesn't affect the code. Buy the hubs whenever the budget says |

---

## 4. Wiring and robot configuration

### Suggested wiring
You can use any ports, as long as the **names** in the configuration match.

| Hub | Port | Device | Config name |
|---|---|---|---|
| Control Hub | Motor 0 | Front left drive | `left_front_drive` |
| Control Hub | Motor 1 | Back left drive | `left_back_drive` |
| Control Hub | Motor 2 | Front right drive | `right_front_drive` |
| Control Hub | Motor 3 | Back right drive | `right_back_drive` |
| Expansion Hub | Motor 0 | Launcher | `launcher` |
| Expansion Hub | Motor 1 | Intake | `intake` |
| Control Hub | Servo 0 | Windmill feeder | `windmillServo` (Continuous Rotation Servo) |
| Control Hub | Servo 1 | Left intake servo | `left_intake_servo` (Continuous Rotation Servo) |
| Control Hub | Servo 2 | Right intake servo | `right_intake_servo` (Continuous Rotation Servo) |
| Control Hub | USB 3.0 (blue) | Limelight 3A | `limelight` |
| Control Hub | I2C 0 (built in) | IMU | `imu` |

**Wiring tips:**
- **Encoder cables:** each motor's encoder cable goes into the encoder port **right next to that motor's power port**. If they're swapped, the launcher speed and the odometry will be wrong.
- **Servo mode:** the goBILDA 2000 Series *Dual Mode* servos must be set to **continuous rotation** mode with the Servo Programmer that comes in the kit. If you skip this, the windmill and intake servos will only turn part way and stop.
- **Expansion Hub cable:** connect it to the Control Hub with the RS485 cable, and give it its own power from the Control Hub.

### Making the configuration (Driver Station)
1. On the Driver Station, open the menu (⋮), choose **Configure Robot**, then **New**.
2. Add every device in the table above, using the **exact** names. Pick "Continuous Rotation Servo" for the 3 servos and "Limelight3A" for the camera.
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
| 5 | Comes back, aims, and launches again | 2 each / 20 per TIP |
| 6 | At **25 s**, it always stops and drives into our LOADING ZONE | **PARK: 5**, which helps earn the SWARM ranking point |

**Before the match (during INIT)**, the drive coach sets these on gamepad 1. The screen shows what's selected:

| Button | Option |
|---|---|
| Dpad up / down | Start position (1 = near our HIVE, 2 = audience side) |
| Dpad left / right | Wait 0-15 s before moving, so we don't crash into our partner |
| X | Pollen hunt on / off |
| Y | Park on / off |

INIT also shows **"Hive tags seen"**, which is a quick check that the camera works before the match starts.

### TeleOp (2:00): `RED TeleOp - BIOBUZZ` or `BLUE TeleOp - BIOBUZZ`
- The Auto automatically picks the matching TeleOp.
- The robot remembers its position from Auto.
- Driving is **field-centric**: pushing the stick away from you always moves the robot away from you, whichever way the robot is facing.

**Driver (gamepad 1)**

| Control | What it does |
|---|---|
| Left stick | Drive / strafe |
| Right stick (left/right) | Turn |
| Left trigger (hold) | Slow mode, for lining up |
| **Right bumper (hold)** | **Pollen assist:** the camera drives to the best pile of POLLEN and runs the intake. Touch a stick to take control back |
| **Left bumper (hold)** | **HIVE aim:** the camera turns the robot toward the upward CELL while you strafe. A short buzz means it's lined up |
| Back / Share | Reset "forward". Point the robot straight away from you first |
| Y | Switch between field-centric and robot-centric driving |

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
├── config/
│   ├── RobotConfig.java     ← THE settings file: names, directions, speeds, wheel sizes
│   └── FieldPoses.java      ← where Auto drives (start, launch, search, park)
│
├── subsystems/              ← one file per part of the robot
│   ├── MecanumDrive.java    ← the 4 wheels
│   ├── Odometry.java        ← turns encoder ticks into position on the field
│   ├── Intake.java          ← intake motor + 2 intake servos
│   └── Launcher.java        ← launcher motor + windmill feeder
│
├── vision/
│   ├── Vision.java          ← the Limelight: pollen finder + HIVE AprilTags
│   └── PollenTracker.java   ← picks the best pile of POLLEN to drive to
│
├── control/
│   ├── PoseController.java  ← "drive to this spot on the field"
│   └── Assist.java          ← camera steering (chase pollen, aim at HIVE)
│
├── opmodes/                 ← what shows up on the Driver Station
│   ├── AutoRed / AutoBlue       (both run BioBuzzAuto.java)
│   └── TeleOpRed / TeleOpBlue   (both run BioBuzzTeleOp.java)
│
└── tuning/                  ← setup tests (group "Setup" on the Driver Station)
    ├── WhatsConnected.java  ← "Test: What's Connected" (works with any configuration)
    ├── DriveMotorTest.java  ← "Test: Drive Motors"
    ├── OdometryTest.java    ← "Test: Odometry + Waypoints"
    └── VisionTest.java      ← "Test: Vision"

limelight/model/             ← the pollen-detecting neural network to upload to the Limelight
```

### Odometry, in plain words
- Every motor has an encoder that counts **ticks** as the wheel turns. On the 312 rpm motor, 537.7 ticks is one full wheel turn, which is 13 inches of travel on a 104 mm wheel.
- Each loop, the code checks how many ticks each wheel moved, converts that to inches, and works out how far the robot moved forward, sideways and how much it turned.
- The gyro gives the turning, which is more reliable than wheel ticks.
- Adding up all those small moves gives the robot's position (x, y, heading) on the field.
- If we add odometry pods later, the same file uses them instead. That's one setting in `RobotConfig.java`.

### Field coordinates (used in `FieldPoses.java`)
- Measured in inches from the **center of the field**.
- **x** goes to the right as seen from the audience. Red's half is negative, blue's is positive.
- **y** goes away from the audience.
- Heading **0°** faces +x. Turning counter-clockwise is positive.
- Positions are written for **red only**. Blue's are worked out automatically.

---

## 7. First robot day checklist

Do these in order, and check each one off.

**Building + Programming together**
- [ ] 1. Wire the robot as in [section 4](#4-wiring-and-robot-configuration). Set the 3 servos to continuous mode.
- [ ] 2. Make the robot configuration on the Driver Station with the exact names.
- [ ] 3. Install the code: open this project in Android Studio, connect to the Control Hub, and press **Run**.

**Programming (robot on a box, wheels in the air)**
- [ ] 4. Run **Test: What's Connected** to see every device and spin one motor at a time, then **Test: Drive Motors**.
  - Hold X/Y/A/B. Each wheel must roll **forward**, and its tick count must go **up**.
  - If a wheel rolls backward, flip its `REVERSE_...` setting in `RobotConfig.java`.

**Programming (robot on the floor)**
- [ ] 5. Run **Test: Odometry + Waypoints** and do the 3 checks:
  - Push the robot **48 in forward** along a tape measure. It should read about 48. If not, check the wheel size and ticks-per-rev settings.
  - Push it **48 in sideways**. If it reads short, raise `STRAFE_MULTIPLIER` (set it to 48 ÷ the number it shows).
  - **Spin it 10 times** and put it back where it started. The heading should be back near 0°.
- [ ] 6. **Launcher:**
  - Run TeleOp, press A on gamepad 2, then hold RB to shoot.
  - Use dpad up/down until POLLEN lands in the CELL.
  - Put that number in `LAUNCH_RPM`.
- [ ] 7. **Limelight (if we have one):**
  - Plug it into a laptop and open `http://limelight.local:5801`.
  - **Pipeline 0:** AprilTag, family 36h11.
  - **Pipeline 2:** Neural Detector. Upload the 2 files from `limelight/model/`. Set CPU runtime, confidence 0.3, **exposure 2000**, gain 15.
  - Mount it tilted **up**, because the HIVE tags are on the **bottom** of the CELLs.
  - Run **Test: Vision**. Write down `tx` when the launcher is lined up, and put it in `AIM_TX_OFFSET_DEG`. Write down the pollen `area` when a ball is at the intake, and put it in `CHASE_STOP_AREA`.
- [ ] 8. **Field positions (needs a field or taped-out tiles):**
  - Put the robot at Start 1 on the **red** side.
  - Run **Test: Odometry + Waypoints**, drive to the launch spot, the search spot and the LOADING ZONE, and press **A** at each one.
  - Copy the numbers it shows into `FieldPoses.java`. **The numbers in there now are placeholders.**
- [ ] 9. **Blue side:** check `Alliance.SYMMETRY` against the field drawings in the manual (Figures 9-4/9-5). `ROTATE` means the field is rotated 180°, `MIRROR` means it's a left/right mirror image. Then do one blue test run.
- [ ] 10. **Time the Auto.** It must be parked before 30 s. If it isn't, lower `AUTO_PARK_DEADLINE_S` or turn the pollen hunt off.

---

## 8. When something goes wrong

| Problem | Likely cause | Fix |
|---|---|---|
| `Unable to find a hardware device with name "..."` | The program wants a device that isn't in the active robot configuration | Read the name in quotes. On the Driver Station: ⋮ → Configure Robot → add or rename that device, Save, Activate |
| `No front left drive motor. ...` | None of the motor names look like that wheel | The message lists the names it did find. Rename the right one (`left_front_drive`, `frontLeft`, `FL` and similar all work) |
| "NOT FOUND in config: ..." on the screen | A name in the configuration doesn't match | Fix the name on the Driver Station, or in `RobotConfig.java` |
| Robot spins when you push forward | A drive motor is reversed | Run **Test: Drive Motors** and flip that wheel's `REVERSE_...` |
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
- **G402:** in Auto, the pollen hunt stops before the robot gets near the center line, so we never go onto the other alliance's side.
- **G407:** the robot never collects more than 4 balls at once.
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
- The **device names, motor directions and launcher settings** match goBILDA's [StarterBot with Mecanum Wheels](https://www.gobilda.com/ftc-starterbot-with-mecanum-wheels-resource-guide-2026-2027/) example code.
- The **project template** is the official [FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController) v12.0 (`README-FTC-SDK.md`).
