package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;

/** Bearing-only aim; never commands translation or extrapolates a lost camera target. */
public final class HorizontalAimController {
    private final double kp;
    private final double maxTurn;
    private final double tolerance;
    private final double bearingOffset;
    private final long maxAgeNanos;

    public HorizontalAimController(double kp, double maxTurn, double tolerance,
                                   double bearingOffset, long maxAgeNanos) {
        if (!Double.isFinite(kp) || kp <= 0 || !Double.isFinite(maxTurn)
                || maxTurn <= 0 || maxTurn > 1 || !Double.isFinite(tolerance)
                || tolerance < 0 || !Double.isFinite(bearingOffset) || maxAgeNanos <= 0) {
            throw new IllegalArgumentException("Invalid horizontal aim configuration");
        }
        this.kp = kp;
        this.maxTurn = maxTurn;
        this.tolerance = tolerance;
        this.bearingOffset = bearingOffset;
        this.maxAgeNanos = maxAgeNanos;
    }

    public boolean hasTarget(TargetObservation target, long nowNanos) {
        return target != null && target.isFresh(nowNanos, maxAgeNanos)
                && Double.isFinite(target.bearingRadians);
    }

    public boolean isAligned(TargetObservation target, long nowNanos) {
        return hasTarget(target, nowNanos)
                && Math.abs(target.bearingRadians - bearingOffset) <= tolerance;
    }

    public double calculate(TargetObservation target, long nowNanos) {
        if (!hasTarget(target, nowNanos) || isAligned(target, nowNanos)) {
            return 0.0;
        }
        // Same bearing-to-drive convention as AutoAlignController.
        return MathUtil.clamp(-(target.bearingRadians - bearingOffset) * kp, -maxTurn, maxTurn);
    }
}
