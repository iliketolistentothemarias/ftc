package org.firstinspires.ftc.teamcode.odometry;

import org.firstinspires.ftc.teamcode.util.Pose2d;

/** Anything that can tell us where the robot is on the field. */
public interface PoseSource {
    /** Read the sensors. Call once per loop. */
    void update();

    Pose2d getPose();

    /** Tell it where the robot really is (for example, the AUTO start position). */
    void setPose(Pose2d pose);

    /** Short text for the Driver Station. */
    String status();
}
