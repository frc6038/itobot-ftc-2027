package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.teamcode.config.RobotConfig.Vision;
import org.firstinspires.ftc.teamcode.math.AngleMath;

/** Upright planar mounts in the robot frame. Metres forward/left, yaw CCW from rear. */
public final class VisionMount {
    public static final VisionMount UNKNOWN = new VisionMount(Double.NaN, Double.NaN, Double.NaN);
    public static final VisionMount ROBOT = new VisionMount(0, 0, 0);
    public final double forward, left, yaw;

    public VisionMount(double forward, double left, double yaw) {
        this.forward = forward;
        this.left = left;
        this.yaw = yaw;
    }

    public boolean valid() {
        return Math.abs(forward) <= 1 && Math.abs(left) <= 1 && Math.abs(yaw) < Math.PI / 2;
    }

    public static boolean usable(TargetObservation t) {
        return t != null && t.visible && t.rangeMeters > 0 && Double.isFinite(t.rangeMeters)
                && Math.abs(t.bearingRadians) < Math.PI / 2 && Math.abs(t.yawRadians) <= Math.PI;
    }

    /** Current camera coordinates to the old optical origin, assuming unchanged upright rear view. */
    public static TargetObservation previousCamera(TargetObservation raw) {
        if (!usable(raw) || !raw.rawCamera || !(raw.yMeters > 0)
                || !Double.isFinite(raw.xMeters + raw.yMeters + raw.zMeters + raw.elevationRadians))
            return TargetObservation.NONE;
        // Camera right and forward oppose robot right and forward. Up is common.
        double x = raw.xMeters - Vision.CAMERA_DX_M;
        double y = raw.yMeters - Vision.CAMERA_DY_M;
        double z = raw.zMeters + Vision.CAMERA_DZ_M;
        double range = Math.hypot(x, y);
        if (!(y > 0) || !Double.isFinite(range + z)) return TargetObservation.NONE;
        return new TargetObservation(true, raw.identity, range, Math.atan2(-x, y), raw.yawRadians,
                raw.timestampNanos, raw.coveragePercent, x, y, z, Math.atan2(z, range), false);
    }

    /** Project from the previous optical origin onto a rear-facing planar aim axis. */
    public TargetObservation project(TargetObservation previous, VisionMount destination) {
        if (!valid() || destination == null || !destination.valid()
                || !usable(previous) || previous.rawCamera || !Double.isFinite(previous.zMeters))
            return TargetObservation.NONE;
        double a = yaw + previous.bearingRadians;
        double f = destination.forward - forward + previous.rangeMeters * Math.cos(a);
        double l = destination.left - left + previous.rangeMeters * Math.sin(a);
        TargetObservation result = new TargetObservation(true, previous.identity, Math.hypot(f, l),
                AngleMath.normalizeRadians(Math.atan2(l, f) - destination.yaw),
                AngleMath.normalizeRadians(previous.yawRadians + yaw - destination.yaw),
                previous.timestampNanos, previous.coveragePercent);
        return usable(result) ? result : TargetObservation.NONE;
    }
}
