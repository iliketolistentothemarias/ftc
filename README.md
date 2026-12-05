# BIOBUZZ 2026-27 Robot Code

FTC SDK 12.0 · mecanum drive · tick odometry · Limelight 3A · no extra libraries

This is complete TeleOp and Autonomous code for BIOBUZZ. It compiles against FTC SDK 12.0.
It has **not yet run on a real robot**, so before a match you need to work through the setup checklist below.

## What it does

### Autonomous (30 s): `RED Auto - BIOBUZZ` / `BLUE Auto - BIOBUZZ`
| Step | What happens | Points |
|---|---|---|
| 1 | Drives off the wall to the launch spot while the flywheel spins up | LEAVE 3 |
| 2 | Aims at our **upward CELL** using the AprilTags under it (red 30-37, blue 38-45). With no tags in view, it aims by odometry | |
| 3 | Launches the 4 pre-loaded POLLEN, feeding only while the flywheel is at speed | 2 per POLLEN in the CELL, 20 per HIVE TIP |
| 4 | Drives to the search spot and uses the camera to chase POLLEN, intaking up to 4 (G407). It stops if it gets close to the center line (G402) | |
| 5 | Comes back, aims and launches again | |
| 6 | At **25 s**, stops whatever it's doing and parks in our LOADING ZONE | PARK 5 (also counts toward the SWARM RP) |

During **INIT**, gamepad 1 sets the options. The Driver Station shows what is selected.
- dpad up/down: start position
- dpad left/right: start delay (0-15 s)
- X: pollen hunt on/off
- Y: park on/off

INIT also shows whether the camera can see our HIVE tags, which is a quick check before the match.

### TeleOp (2:00): `RED TeleOp - BIOBUZZ` / `BLUE TeleOp - BIOBUZZ`
The Auto preselects the matching TeleOp, and the robot's position carries over from Auto.

| Gamepad 1 (driver) | |
|---|---|
| Left stick / right stick X | Field-centric drive / turn |
| Left trigger | Slow mode |
| **Hold right bumper** | **Pollen assist:** the camera steers to the best pile and runs the intake. Touch a stick to take over |
| **Hold left bumper** | **Hive aim:** the camera turns the robot to the upward CELL while you strafe. A short rumble means it's lined up |
| Back / Share | Re-zero heading. Point the robot straight away from you first |
| Y | Switch between field-centric and robot-centric |

| Gamepad 2 (operator) | |
|---|---|
| Right / left trigger | Intake in / spit out |
| A | Flywheel on/off |
| Hold right bumper | Launch (feeds only while the flywheel is at speed) |
| Dpad up/down | Launch speed ±100 rpm |

Both controllers rumble at **1:00 left**, when FLOWER scoring and NECTAR-into-FLOWER open (G410), and again at **0:20 left** as the signal to go PARK.

## Files
```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
  config/RobotConfig.java   <- ALL motor names, directions, wheel sizes, speeds, gains
  config/FieldPoses.java    <- Auto start / launch / search / park positions (MEASURE THESE)
  subsystems/Odometry.java  <- tick odometry: 3 dead wheels, 2 dead wheels + IMU, or drive encoders + IMU
  subsystems/MecanumDrive.java, Intake.java, Launcher.java
  vision/Vision.java        <- Limelight: pollen detector + HIVE AprilTags
  vision/PollenTracker.java <- picks the best pile (from the biobuzz-pollen-vision repo)
  control/PoseController.java, Assist.java
  opmodes/                  <- RED/BLUE Auto and TeleOp
  tuning/                   <- Test: Drive Motors, Test: Odometry + Waypoints, Test: Vision
limelight/model/            <- pollen neural-network files to upload to the Limelight
```

## Setup checklist (do these in order)

1. **Open the project:** this repo is a complete FTC SDK 12.0 project. Clone it, open the folder in Android Studio, and press Run with the Control Hub connected. The official SDK notes are in `README-FTC-SDK.md`.
2. **Robot configuration names:** either name your devices to match `RobotConfig.java`, or change the names there.
   - Required: the 4 drive motors and `imu`.
   - Optional: `intake`, `flywheel`, `flywheel2`, `feeder` (servo), `limelight`.
   - If an optional device is missing, the code still runs and telemetry lists it under **NOT FOUND**.
3. **Odometry mode:** in `RobotConfig.ODOMETRY_MODE`, pick `DRIVE_ENCODERS_IMU` (no pods), `TWO_DEAD_WHEELS_IMU`, or `THREE_DEAD_WHEELS`. Then set the wheel sizes and offsets.
4. **Run `Test: Drive Motors`** with the wheels off the ground. Each wheel must roll forward, and the tick counts must go up. Flip `REVERSE_*` for any wheel that doesn't.
5. **Run `Test: Odometry + Waypoints`** and follow the 3 checks in the file header (48 in forward, 48 in sideways, 10 spins).
6. **Limelight setup:**
   - Pipeline 0: AprilTag, family 36h11.
   - Pipeline 2: Neural Detector with the files in `limelight/model/`. Use CPU runtime, confidence 0.3, **exposure 2000**, gain 15.
   - The tags are on the **bottom** of the CELLs, so the camera must tilt up enough to see them from the launch spot.
   - Run `Test: Vision` and set `AIM_TX_OFFSET_DEG` and `CHASE_STOP_AREA` from what it shows.
7. **Launcher:** in TeleOp, use dpad up/down on gamepad 2 to find the rpm that lands in the CELL, then put it in `LAUNCH_RPM`. Set the `FEEDER_OPEN`/`FEEDER_CLOSED` servo positions as well.
8. **Field positions:** put the robot at each start position and use the waypoint recorder (press A) to measure LAUNCH, POLLEN_SEARCH and PARK. Copy the numbers into `FieldPoses.java`.
   - **The current numbers are placeholders.** The manual only shows positions in figures, so they have to be measured on a real field.
9. **Blue side:** check `Alliance.SYMMETRY` against manual Figures 9-4/9-5. `ROTATE` means the field is rotated 180°, `MIRROR` means it's a left/right mirror image. Then do one test run on the blue side.
10. **Time the Auto.** If it isn't parked by 30 s, lower `AUTO_PARK_DEADLINE_S` or turn off the pollen hunt (X).

## Rules the code follows
- **G402:** in Auto, the pollen hunt stops if the robot gets near the center line.
- **G407:** the robot never holds more than 4 balls.
- **G403:** the robot stops completely at the end of Auto.
- **G417:** it only launches at the upward CELL.
- **R704:** it doesn't use FTC Dashboard or video streaming, which are banned during matches.

## What this code assumes
The code assumes your scoring mechanism is a **flywheel launcher with a feeder gate and a roller intake**. If your mechanism is different, change `Launcher.java`/`Intake.java`. The Auto and TeleOp only use `startBurst()`, `updateBurst()`, `spinUp()`, `in()` and `stop()`.

## Credits
The pollen model, the pile-picking logic and the Limelight settings come from [biobuzz-pollen-vision](https://github.com/SASApantheon5193/biobuzz-pollen-vision) by FTC Teams 5193 and 10653 (MIT License, see `LICENSE-pollen-vision`). The model was trained on Roboflow datasets *Biobuzz Pollen* (Junipers Workspace) and *FTC BIOBUZZ Grounded Game Pieces* (Calins Workspace), both CC BY 4.0.
