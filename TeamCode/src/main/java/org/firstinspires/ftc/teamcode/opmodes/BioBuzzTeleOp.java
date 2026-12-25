package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.brain.Autopilot;
import org.firstinspires.ftc.teamcode.brain.Navigator;
import org.firstinspires.ftc.teamcode.config.Field;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.Assist;
import org.firstinspires.ftc.teamcode.dashboard.Dashboard;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Buttons;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;

/**
 * BIOBUZZ TELEOP (2:00). It starts with the AUTOPILOT ON: the driver only drives.
 *
 * AUTOPILOT ON - GAMEPAD 1
 *   left stick            drive. Up = away from you, whichever way the robot faces.
 *                         The intake is always running and points where you drive: just drive over POLLEN.
 *   let go of the stick   (or push it gently) near the HIVE: it turns, aims and launches by itself.
 *                         A bit too close or too far? It moves to a good spot by itself.
 *   push toward a FLOWER  from in front of it: the robot lines itself up. Keep pushing to get the POLLEN.
 *   HOLD A                it drives to the best launch spot and launches
 *   HOLD B                it drives to the LOADING ZONE and PARKS
 *   right stick           turn by hand (always wins)
 *   HOLD left bumper      intake off. No ball sensor on the robot? Hold this when you have 4 (G407).
 *   left trigger          spit balls out           HOLD right bumper    slow
 *   dpad left             "the other CELL is up"   back / share         re-zero heading
 *   X                     AUTOPILOT OFF / ON
 *
 * AUTOPILOT OFF - GAMEPAD 1 (the same as our first test program)
 *   left stick drive, right stick turn, right trigger intake in, left trigger out, HOLD right bumper slow
 *   HOLD A pollen assist (camera in front), HOLD left bumper hive aim, Y robot-centric / field-centric
 *
 * GAMEPAD 2 - OPERATOR
 *   HOLD right bumper     launch by hand (feeds only while the launcher is at speed)
 *   dpad up / down        AUTOPILOT ON: shots 1% faster / slower.  OFF: launch speed +/- 100 rpm
 *   A                     launcher on/off (autopilot off)
 *   X                     "the other CELL is up"
 *   triggers              intake in / out
 *
 * Rumble: 3 short = the HIVE TIPPED, go to the other side. 1:00 left = 2 short (FLOWER scoring opens).
 * Long = go PARK now (hold B).
 */
public abstract class BioBuzzTeleOp extends LinearOpMode {

    protected abstract Alliance alliance();

    private static final double STICK_DEADBAND = 0.08;
    /** Below this the driver is "letting the robot aim". */
    private static final double GENTLE = 0.5;
    private static final double SLOW_MODE = 0.4;
    /** Mecanum wheels are weaker sideways, so push a bit harder. */
    private static final double STRAFE_BOOST = 1.1;
    /** With the stick let go it may move this far by itself to get a good shot. */
    private static final double MOVE_BY_ITSELF_IN = 22;
    /** After running empty: drive this far with the intake on before trying to launch again. */
    private static final double MAYBE_LOADED_AFTER_IN = 12;

    private Robot robot;
    private Autopilot pilot;
    private Buttons driver, operator;

    private boolean autopilotOn = true;
    private String doing = "";
    private Field.Side lastUp;
    private boolean maybeLoaded = true;
    private double collectedDistance = 0;
    private Pose2d lastPose;
    /** Only right with a ball sensor. It starts with 4 pre-loads, or with what AUTO had left. */
    private int onBoard = RobotConfig.MAX_CONTROLLED;
    private int lastTaken = 0, lastLaunched = 0;

    // For driving by hand
    private boolean fieldCentric = false;
    private boolean launcherOn = false;
    private double launchRpm = RobotConfig.LAUNCH_RPM;
    private boolean pollenAssist = false;
    private boolean wasLinedUp = false;

    private boolean rumbledAt60 = false, rumbledToPark = false;

    @Override
    public void runOpMode() {
        robot = new Robot(this);
        pilot = new Autopilot(robot, alliance(), false, true);
        driver = new Buttons(gamepad1);
        operator = new Buttons(gamepad2);
        chooseStartingPosition();

        ElapsedTime match = new ElapsedTime();
        lastPose = robot.pose();
        lastUp = pilot.hive.up();
        while (opModeIsActive()) {
            robot.update();
            driver.update();
            operator.update();
            pilot.update();
            double secondsLeft = RobotConfig.TELEOP_SECONDS - match.seconds();

            if (driver.x()) {
                autopilotOn = !autopilotOn;
                robot.launcher.stop();
                Dashboard.event("Autopilot " + (autopilotOn ? "ON" : "OFF"));
            }
            if (driver.back()) robot.odometry.setPose(robot.pose().withHeading(alliance().driverForwardHeading()));
            if (operator.x() || (autopilotOn && driver.left())) pilot.hive.flip("the drivers said so");

            if (autopilotOn) {
                autopilot();
            } else {
                pilot.spin = false;
                driveByHand();
                launchByHand();
            }
            reminders(secondsLeft);
            showTelemetry(secondsLeft);
        }
        robot.stopAll();
        robot.vision.stop();
    }

    /** Continue from where AUTO left us, otherwise pick where the robot stands. */
    private void chooseStartingPosition() {
        Pose2d fromAuto = PoseStorage.recent(alliance());
        if (fromAuto != null) {
            robot.odometry.setPose(fromAuto);
            onBoard = PoseStorage.ballsOnBoard;
            if (PoseStorage.raisedCell != null) pilot.hive.set(PoseStorage.raisedCell, PoseStorage.cellWeight);
        }
        int choice = 0;
        while (opModeInInit()) {
            robot.update();
            driver.update();
            telemetry.addLine("BIOBUZZ TELEOP - " + alliance());
            if (fromAuto != null) {
                telemetry.addData("Position", "from AUTO " + robot.pose());
            } else {
                FieldPoses.Start[] starts = FieldPoses.Start.values();
                if (driver.up() || driver.down()) choice = (choice + 1) % (starts.length + 1);
                boolean parked = choice == starts.length;
                robot.odometry.setPose(alliance().fromRed(parked ? FieldPoses.PARK : starts[choice].redPose));
                telemetry.addLine("AUTO did not run. Put the robot EXACTLY here, or the autopilot can't aim:");
                telemetry.addData("Start (dpad up/down)", parked ? "in the LOADING ZONE" : starts[choice].label);
            }
            robot.addTelemetry(telemetry);
            telemetry.update();
        }
    }

    // ------------------------------------------------------------------ AUTOPILOT ON
    private void autopilot() {
        noticeLoading();
        double scale = gamepad1.right_bumper ? SLOW_MODE : 1.0;
        double forward = -gamepad1.left_stick_y * scale, left = -gamepad1.left_stick_x * scale;
        double push = Math.hypot(forward, left);
        boolean full = robot.intake.counts() && onBoard >= RobotConfig.MAX_CONTROLLED;

        if (gamepad1.b) { // PARK
            pilot.launcher.hold();
            robot.intake.stop();
            pilot.spin = false;
            robot.launcher.stop();
            pilot.driver.driveTo(pilot.brain.park(), 1.0);
            doing = "driving to PARK";
            return;
        }

        boolean canScoreHere = pilot.launcher.shot().chance >= RobotConfig.LAUNCH_MIN_CHANCE;
        boolean goLaunch = gamepad1.a && maybeLoaded;
        if (maybeLoaded && push < STICK_DEADBAND && !canScoreHere) { // almost right: do the last bit for the driver
            Pose2d spot = pilot.brain.nearestSpot(robot.pose(), pilot.hive.up());
            goLaunch |= spot.distanceTo(robot.pose()) < MOVE_BY_ITSELF_IN;
        }
        Pose2d flower = full || goLaunch || push < 0.2 ? null : flowerAhead(forward, left);
        boolean aiming = maybeLoaded && (goLaunch || (canScoreHere && flower == null && (full || push < GENTLE)));
        pilot.spin = maybeLoaded;
        if (!maybeLoaded) robot.launcher.stop();

        // 1. Which way to turn
        double turn;
        if (Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND) {
            turn = -gamepad1.right_stick_x * scale;
            aiming = false;
        } else if (aiming) {
            turn = pilot.launcher.aimTurn();
        } else if (flower != null) {
            turn = Navigator.turnPower(Pose2d.wrap(flower.heading - robot.pose().heading), robot.turnRate());
        } else if (push > 0.2) { // the intake looks where we drive
            double travel = Math.atan2(left, forward) + alliance().driverForwardHeading();
            turn = 0.7 * Navigator.turnPower(Pose2d.wrap(travel - robot.pose().heading), robot.turnRate());
        } else {
            turn = 0;
        }

        // 2. Drive
        if (goLaunch && !(canScoreHere && pilot.launcher.launch())) {
            Pose2d spot = pilot.brain.nearestSpot(robot.pose(), pilot.hive.up());
            pilot.driver.driveTo(spot.withHeading(pilot.launcher.aimHeading()), 1.5);
            if (robot.pose().distanceTo(spot) < 2) robot.drive.drive(0, 0, turn);
        } else if (flower != null) {
            driveIntoFlower(flower, forward, left, turn);
        } else {
            driveFromDriversView(forward, left * STRAFE_BOOST, turn);
        }

        // 3. Launch and collect
        boolean launching = gamepad2.right_bumper ? feedByHand() : aiming && pilot.launcher.launch();
        if (launching) {
            doing = "LAUNCHING";
            return;
        }
        pilot.launcher.hold();
        doing = flower != null ? "lining up with the FLOWER" : aiming ? "aiming: " + pilot.launcher.waitingFor() : maybeLoaded ? "collecting. " + advice() : "collecting";
        double out = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
        if (out > STICK_DEADBAND) robot.intake.set(-out);
        else if (full || aiming || gamepad1.left_bumper) robot.intake.stop(); // G407: never take a 5th
        else robot.intake.in();
    }

    /** The FLOWER the driver is pushing toward, if the robot is about in front of it. Otherwise null. */
    private Pose2d flowerAhead(double forward, double left) {
        double travel = Math.atan2(left, forward) + alliance().driverForwardHeading();
        Pose2d p = robot.pose();
        for (Pose2d f : Field.FLOWERS) {
            double cos = Math.cos(f.heading), sin = Math.sin(f.heading);
            double ahead = (f.x - p.x) * cos + (f.y - p.y) * sin, side = -(f.x - p.x) * sin + (f.y - p.y) * cos;
            if (ahead > 0 && ahead < 36 && Math.abs(side) < 9
                    && Math.abs(Pose2d.wrap(travel - f.heading)) < Math.toRadians(40)) return f;
        }
        return null;
    }

    /** The driver decides how fast, the robot keeps itself in the middle. Slower until it is straight. */
    private void driveIntoFlower(Pose2d f, double forward, double left, double turn) {
        Pose2d p = robot.pose();
        double cos = Math.cos(f.heading), sin = Math.sin(f.heading);
        double side = -(f.x - p.x) * sin + (f.y - p.y) * cos;
        boolean straight = Math.abs(side) < 1.5 && Math.abs(Pose2d.wrap(f.heading - p.heading)) < Math.toRadians(8);
        double push = Math.hypot(forward, left);
        double travel = Math.atan2(left, forward) + alliance().driverForwardHeading();
        double sidewaysStick = push * Math.sin(Pose2d.wrap(travel - f.heading));
        // The driver sees it better when the robot's idea of its position is a bit off: their sideways push wins.
        boolean driverSteers = Math.abs(sidewaysStick) > 0.15 && Math.abs(side) < 5;
        double across = driverSteers ? 0.6 * sidewaysStick : Math.max(-0.5, Math.min(0.5, 0.08 * side));
        double in = straight || driverSteers ? 0.6 * push : 0.12;
        robot.drive.driveField(in * cos - across * sin, in * sin + across * cos, turn, p.heading);
    }

    /** Where the driver should go to launch. */
    private String advice() {
        String a = pilot.launcher.shot().advice;
        return a.isEmpty() ? "Let go of the stick to launch" : "To launch: " + a;
    }

    /**
     * Could there be balls on board? With a ball sensor we know. Without one: yes after driving a bit with
     * the intake on, no after feeding for a while with nothing coming out.
     */
    private void noticeLoading() {
        Pose2d now = robot.pose();
        if (robot.intake.power() > 0.5) collectedDistance += now.distanceTo(lastPose);
        lastPose = now;

        int taken = robot.intake.taken(), launched = robot.launcher.launched();
        onBoard = Math.max(0, onBoard + (taken - lastTaken) - (launched - lastLaunched));
        lastTaken = taken;
        lastLaunched = launched;

        if (maybeLoaded && pilot.launcher.empty()) {
            maybeLoaded = false;
            onBoard = 0;
            collectedDistance = 0;
        }
        boolean loadedNow = robot.intake.counts() ? onBoard > 0 : collectedDistance > MAYBE_LOADED_AFTER_IN;
        if (!maybeLoaded && loadedNow) {
            maybeLoaded = true;
            pilot.launcher.loaded();
        }
    }

    private boolean feedByHand() {
        if (!robot.launcher.atSpeed()) return false;
        robot.launcher.feedOn();
        robot.intake.transfer();
        return true;
    }

    // ------------------------------------------------------------------ AUTOPILOT OFF: driver (gamepad 1)
    private void driveByHand() {
        if (driver.y()) fieldCentric = !fieldCentric;

        double scale = gamepad1.right_bumper ? SLOW_MODE : 1.0;
        double forward = -gamepad1.left_stick_y * scale;  // stick up = forward
        double left = -gamepad1.left_stick_x * STRAFE_BOOST * scale; // stick left = left
        double turn = -gamepad1.right_stick_x * scale;    // stick right = clockwise

        pollenAssist = gamepad1.a && !touchingSticks();
        if (pollenAssist) {
            chasePollen();
            return;
        }
        doing = fieldCentric ? "field-centric" : "robot-centric";
        if (gamepad1.left_bumper) turn = turnTowardHive(turn);
        else wasLinedUp = false;

        if (fieldCentric) driveFromDriversView(forward, left, turn);
        else robot.drive.drive(forward, left, turn);
    }

    private boolean touchingSticks() {
        return Math.abs(gamepad1.left_stick_x) > STICK_DEADBAND
                || Math.abs(gamepad1.left_stick_y) > STICK_DEADBAND
                || Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND;
    }

    private void chasePollen() {
        PollenTracker.Target target = robot.vision.updatePollen();
        Assist.Command chase = Assist.chasePollen(target);
        if (chase == null) {
            robot.drive.stop();
            doing = "POLLEN: none in view";
        } else if (chase.arrived) {
            robot.drive.drive(RobotConfig.PICKUP_POWER, 0, 0); // roll onto it
            doing = "POLLEN: grabbing";
        } else {
            robot.drive.drive(chase.forward, 0, chase.turn);
            doing = "POLLEN: chasing " + target.count + " ball(s)";
        }
    }

    /** Returns the turn power that points us at the upward CELL, or the driver's own if no tags are in view. */
    private double turnTowardHive(double driversTurn) {
        Assist.Command aim = Assist.aimAtHive(robot.vision.updateHive(alliance()));
        if (aim == null) {
            doing = "AIM: no tags in view";
            wasLinedUp = false;
            return driversTurn;
        }
        if (aim.arrived && !wasLinedUp) gamepad1.rumble(100); // one short buzz
        wasLinedUp = aim.arrived;
        doing = aim.arrived ? "AIM: LINED UP" : "AIM: turning";
        return aim.turn;
    }

    /** "Up" on the stick is away from the drivers, whichever way the robot faces. */
    private void driveFromDriversView(double forward, double left, double turn) {
        double away = alliance().driverForwardHeading();
        double fieldX = forward * Math.cos(away) - left * Math.sin(away);
        double fieldY = forward * Math.sin(away) + left * Math.cos(away);
        robot.drive.driveField(fieldX, fieldY, turn, robot.pose().heading);
    }

    // ------------------------------------------------------------------ AUTOPILOT OFF: intake and launcher
    private void launchByHand() {
        if (operator.a()) launcherOn = !launcherOn;
        boolean launching = gamepad2.right_bumper;
        if (launcherOn || launching) robot.launcher.setRpm(launchRpm);
        else robot.launcher.stop();

        if (launching && feedByHand()) return;
        robot.launcher.feedOff();
        // Either gamepad can run the intake. The harder you squeeze, the faster it goes.
        double in = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
        double out = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
        if (pollenAssist) robot.intake.in();
        else robot.intake.set(in - out);
    }

    // ------------------------------------------------------------------ driver feedback
    private void reminders(double secondsLeft) {
        if (operator.up()) { launchRpm += autopilotOn ? 0 : 100; pilot.launcher.trimPercent += autopilotOn ? 1 : 0; }
        if (operator.down()) {
            if (autopilotOn) pilot.launcher.trimPercent -= 1;
            else launchRpm = Math.max(0, launchRpm - 100);
        }
        if (pilot.hive.up() != lastUp) {
            lastUp = pilot.hive.up();
            gamepad1.rumbleBlips(3);
        }
        if (!rumbledAt60 && secondsLeft <= 60) {
            gamepad1.rumbleBlips(2);
            gamepad2.rumbleBlips(2);
            rumbledAt60 = true;
        }
        if (!rumbledToPark && secondsLeft <= pilot.brain.secondsToPark(robot.pose()) + 4) {
            gamepad1.rumble(800);
            gamepad2.rumble(800);
            rumbledToPark = true;
        }
    }

    private void showTelemetry(double secondsLeft) {
        telemetry.addData("Time left", "%.0f s%s", secondsLeft, rumbledToPark ? "   GO PARK: HOLD B" : "");
        telemetry.addData("Autopilot (X)", autopilotOn ? "ON" : "OFF");
        telemetry.addData("Doing", doing);
        telemetry.addData("Raised CELL", "%s, TIPS after %d more", pilot.hive.up(), pilot.hive.ballsToTip());
        if (autopilotOn) {
            telemetry.addData("Shot", "%.0f in, %.0f%% chance, trim %+.0f%%", pilot.launcher.shot().range,
                    pilot.launcher.shot().chance * 100, pilot.launcher.trimPercent);
            if (robot.intake.counts()) telemetry.addData("Balls on board", onBoard);
        } else {
            telemetry.addData("Launch rpm (dpad)", "%.0f", launchRpm);
        }
        telemetry.addData("Camera", robot.vision.present() ? robot.vision.sees() : "NOT FOUND");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }
}
