package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Works out where the odometry pods are mounted by spinning the robot in place.
 *
 * If the pod positions in RobotConfig are wrong, a robot that only spins looks like it is also
 * moving. We add up that fake movement (seen from the robot) and divide by how far it turned:
 * the answer is how many inches the setting is off. Spin several full turns so real drift cancels out.
 */
public final class PodCalibrator {
    private final double usedForwardPodLeft, usedStrafePodForward;
    private Pose2d last;
    private double turned, fakeForward, fakeLeft;

    /** Pass in the pod positions the odometry is using right now. */
    public PodCalibrator(double usedForwardPodLeft, double usedStrafePodForward, Pose2d start) {
        this.usedForwardPodLeft = usedForwardPodLeft;
        this.usedStrafePodForward = usedStrafePodForward;
        last = start;
    }

    /** Call every loop with the newest position. */
    public void add(Pose2d now) {
        double dTheta = Pose2d.wrap(now.heading - last.heading);
        double dx = now.x - last.x, dy = now.y - last.y;
        double middle = last.heading + dTheta / 2.0;
        fakeForward += dx * Math.cos(middle) + dy * Math.sin(middle);
        fakeLeft += -dx * Math.sin(middle) + dy * Math.cos(middle);
        turned += dTheta;
        last = now;
    }

    public double turns() { return turned / (2 * Math.PI); }

    /** Put this in RobotConfig.FORWARD_POD_LEFT_IN. */
    public double forwardPodLeft() { return usedForwardPodLeft - fakeForward / turned; }

    /** Put this in RobotConfig.STRAFE_POD_FORWARD_IN. */
    public double strafePodForward() { return usedStrafePodForward + fakeLeft / turned; }
}
