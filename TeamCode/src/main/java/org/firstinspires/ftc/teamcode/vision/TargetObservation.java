package org.firstinspires.ftc.teamcode.vision;

/** Immutable, target-relative AprilTag information; it is deliberately not a field-pose estimate. */
public final class TargetObservation {
    public static final TargetObservation NONE = new TargetObservation(false, "", Double.NaN,
            Double.NaN, Double.NaN, 0L);

    /** SDK cluster coverage, not a probability. NaN when unavailable. */
    public final double coveragePercent;
    public final double xMeters, yMeters, zMeters, elevationRadians;
    final boolean rawCamera;
    public final boolean visible;
    public final String identity;
    public final double rangeMeters;
    public final double bearingRadians;
    public final double yawRadians;
    public final long timestampNanos;

    public TargetObservation(boolean visible, String identity, double rangeMeters, double bearingRadians,
                             double yawRadians, long timestampNanos) {
        this(visible, identity, rangeMeters, bearingRadians, yawRadians, timestampNanos, Double.NaN);
    }

    public TargetObservation(boolean visible, String identity, double rangeMeters, double bearingRadians,
                             double yawRadians, long timestampNanos, double coveragePercent) {
        this(visible, identity, rangeMeters, bearingRadians, yawRadians, timestampNanos,
                coveragePercent, Double.NaN, Double.NaN, Double.NaN, Double.NaN, false);
    }

    public static TargetObservation camera(String id, double range, double bearing, double yaw,
            long timestamp, double coverage, double x, double y, double z, double elevation) {
        return new TargetObservation(true, id, range, bearing, yaw, timestamp, coverage,
                x, y, z, elevation, true);
    }

    TargetObservation(boolean visible, String identity, double rangeMeters, double bearingRadians,
            double yawRadians, long timestampNanos, double coveragePercent, double x, double y,
            double z, double elevation, boolean rawCamera) {
        this.xMeters = x;
        this.yMeters = y;
        this.zMeters = z;
        this.elevationRadians = elevation;
        this.rawCamera = rawCamera;
        this.coveragePercent = coveragePercent;
        this.visible = visible;
        this.identity = identity;
        this.rangeMeters = rangeMeters;
        this.bearingRadians = bearingRadians;
        this.yawRadians = yawRadians;
        this.timestampNanos = timestampNanos;
    }

    public boolean isFresh(long nowNanos, long maximumAgeNanos) {
        return visible && nowNanos >= timestampNanos && nowNanos - timestampNanos <= maximumAgeNanos;
    }
}
