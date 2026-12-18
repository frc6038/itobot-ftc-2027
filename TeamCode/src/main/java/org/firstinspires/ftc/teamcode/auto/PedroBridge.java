package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Route.*;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.geometry.Pose;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Vector;

import org.firstinspires.ftc.teamcode.drive.*;

/** Pedro reads the same immutable loop sample even when vision owns the wheels. */
final class PedroBridge extends Drivetrain implements Localizer {
    private final EncoderPose pose;
    private double x, y;
    private final MecanumKinematics mixer = new MecanumKinematics();
    WheelSpeeds output = WheelSpeeds.STOP;

    PedroBridge(EncoderPose pose, double x, double y) {
        this.pose = pose;
        this.x = x;
        this.y = y;
    }

    public Pose getPose() {
        return inches(pose.getPose());
    }

    public Pose getVelocity() {
        return new Pose(pose.vx / IN, pose.vy / IN, pose.omega);
    }

    public Vector getVelocityVector() {
        return getVelocity().getAsVector();
    }

    public void setStartPose(Pose p) {
        throw new UnsupportedOperationException();
    }

    public void setPose(Pose p) {
        throw new UnsupportedOperationException();
    }

    public void update() {} // EncoderPose sampled before dispatch to any owner.

    public double getTotalHeading() {
        return pose.total;
    }

    public double getForwardMultiplier() {
        return pose.forward / IN;
    }

    public double getLateralMultiplier() {
        return pose.lateral / IN;
    }

    public double getTurningMultiplier() {
        return 1;
    }

    public void resetIMU() {} // Continuous yaw, no hardware reset.

    public double getIMUHeading() {
        return getPose().getHeading();
    }

    public boolean isNAN() {
        return !pose.valid;
    }

    public double[] calculateDrive(Vector correction, Vector turn, Vector path, double h) {
        Vector v = correction.plus(path);
        Vector axis = new Vector(1, h);
        // Positive wheel-mixer rotation is a right turn. Pedro positive yaw is CCW.
        double right = -axis.cross(v) * x / y;
        double forward = axis.dot(v);
        double clockwise = -axis.dot(turn);
        if (!Double.isFinite(right + forward + clockwise))
            throw new IllegalStateException("Invalid path command");
        // Preserve the vector ratios before DriveIntent clamps individual axes.
        double scale =
                Math.max(
                        1,
                        Math.max(
                                Math.abs(right), Math.max(Math.abs(forward), Math.abs(clockwise))));
        WheelSpeeds w =
                mixer.toWheelSpeeds(
                        new DriveIntent(right / scale, forward / scale, clockwise / scale));
        return new double[] {w.frontLeft, w.frontRight, w.rearLeft, w.rearRight};
    }

    public void runDrive(double[] d) {
        if (d.length != 4 || !Double.isFinite(d[0] + d[1] + d[2] + d[3]))
            throw new IllegalArgumentException("Invalid wheel demands");
        WheelSpeeds w = new WheelSpeeds(d[0], d[1], d[2], d[3]);
        double k =
                Math.min(
                        1,
                        maxPowerScaling
                                / Math.max(
                                        1e-9,
                                        Math.max(
                                                Math.max(
                                                        Math.abs(w.frontLeft),
                                                        Math.abs(w.frontRight)),
                                                Math.max(
                                                        Math.abs(w.rearLeft),
                                                        Math.abs(w.rearRight)))));
        output =
                new WheelSpeeds(w.frontLeft * k, w.frontRight * k, w.rearLeft * k, w.rearRight * k);
    }

    public void breakFollowing() {
        output = WheelSpeeds.STOP;
    }

    public void updateConstants() {}

    public void startTeleopDrive() {
        throw new UnsupportedOperationException();
    }

    public void startTeleopDrive(boolean brake) {
        throw new UnsupportedOperationException();
    }

    public double xVelocity() {
        return x;
    }

    public double yVelocity() {
        return y;
    }

    public void setXVelocity(double v) {
        x = v;
    }

    public void setYVelocity(double v) {
        y = v;
    }

    public double getVoltage() {
        return Double.NaN; // No drivetrain voltage compensation.
    }

    public String debugString() {
        return "ITOBOT";
    }
}
