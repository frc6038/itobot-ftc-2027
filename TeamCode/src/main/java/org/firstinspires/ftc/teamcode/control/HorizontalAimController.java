package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.util.MathUtil;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;

/** Bearing-only aim; never commands translation or extrapolates a lost camera target. */
public final class HorizontalAimController {
    private final double kp;
    private final double maxTurn;
    private final double minTurn;
    private final double tolerance;
    private final double bearingOffset;
    private final long maxAgeNanos;

    public HorizontalAimController(double kp, double minTurn, double maxTurn, double tolerance,
                                   double bearingOffset, long maxAgeNanos) {
        if (!Double.isFinite(kp) || kp <= 0 || !Double.isFinite(minTurn)
                || minTurn <= 0 || !Double.isFinite(maxTurn)
                || maxTurn < minTurn || maxTurn > 1 || !Double.isFinite(tolerance)
                || tolerance < 0 || !Double.isFinite(bearingOffset) || maxAgeNanos <= 0) {
            throw new IllegalArgumentException("Invalid horizontal aim configuration");
        }
        this.kp = kp;
        this.minTurn = minTurn;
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
        double error = target.bearingRadians - bearingOffset;
        double output = MathUtil.clamp(-error * kp, -maxTurn, maxTurn);
        if (Math.abs(output) < minTurn) {
            output = Math.copySign(minTurn, output);
        }
        return output;
    }
}
