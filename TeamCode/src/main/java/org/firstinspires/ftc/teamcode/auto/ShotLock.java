package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;

import org.firstinspires.ftc.teamcode.control.HorizontalAimController;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;

public final class ShotLock {
    static final long SETTLE_MS = 150;
    private final String alliance;
    private final double minRange, maxRange;
    private final HorizontalAimController aim;
    private String id = "";
    private long first, last;
    private int frames;
    double turn;

    ShotLock(Calibration c) {
        this("RED", c.aimOffsetRad, c.minRangeMeters, c.maxRangeMeters);
    }

    public ShotLock(String alliance, double offset, double minRange, double maxRange) {
        this.alliance = alliance;
        this.minRange = minRange;
        this.maxRange = maxRange;
        aim =
                new HorizontalAimController(
                        AIM_KP,
                        AIM_MIN_TURN,
                        AIM_MAX_TURN,
                        AIM_TOLERANCE_RADIANS,
                        offset,
                        MAX_TARGET_AGE_NANOS);
    }

    public void reset() {
        id = "";
        frames = 0;
        last = 0;
        turn = 0;
    }

    public boolean update(TargetObservation t, long now, boolean still) {
        if (!aim.hasTarget(t, now)
                || !("RED".equals(alliance) || "BLUE".equals(alliance))
                || !((alliance + " SCORING").equals(t.identity)
                        || (alliance + " AUDIENCE").equals(t.identity))
                || !Double.isFinite(t.yawRadians)
                || Math.abs(t.bearingRadians) >= Math.PI / 2
                || !(minRange > 0 && minRange < maxRange && Double.isFinite(maxRange))
                || !(t.rangeMeters >= minRange && t.rangeMeters <= maxRange)
                || t.timestampNanos <= 0
                || t.timestampNanos < last) {
            reset();
            return false;
        }
        if (!id.equals(t.identity) || t.timestampNanos - last > MAX_TARGET_AGE_NANOS) reset();
        id = t.identity;
        turn = aim.calculate(t, now);
        if (turn != 0 || !still) {
            frames = 0;
            last = t.timestampNanos;
            return false;
        }
        if (t.timestampNanos > last) {
            last = t.timestampNanos;
            if (frames++ == 0) first = last;
        }
        return frames >= 3 && last - first >= SETTLE_MS * 1000000L;
    }
}
