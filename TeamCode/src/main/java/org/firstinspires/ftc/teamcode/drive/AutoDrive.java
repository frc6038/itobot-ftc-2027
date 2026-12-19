package org.firstinspires.ftc.teamcode.drive;

/** Only forward and clockwise turn are representable. Common scaling preserves curvature. */
public final class AutoDrive {
    private AutoDrive() {}

    public static WheelSpeeds mix(double forward, double clockwise) {
        double l = forward + clockwise, r = forward - clockwise;
        double scale = Math.max(1, Math.max(Math.abs(l), Math.abs(r)));
        if (!Double.isFinite(scale))
            throw new IllegalArgumentException("Invalid autonomous demand");
        return new WheelSpeeds(l / scale, r / scale, l / scale, r / scale);
    }

    public static void check(WheelSpeeds w) {
        if (w == null
                || w.frontLeft != w.rearLeft
                || w.frontRight != w.rearRight
                || !(Math.max(Math.abs(w.frontLeft), Math.abs(w.frontRight)) <= 1))
            throw new IllegalArgumentException("Autonomous requires bounded paired wheel commands");
    }
}
