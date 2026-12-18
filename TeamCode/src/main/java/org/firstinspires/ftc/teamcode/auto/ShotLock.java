package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;

import org.firstinspires.ftc.teamcode.control.HorizontalAimController;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;

final class ShotLock {
    private final Calibration c;
    private final HorizontalAimController aim;
    private String id = "";
    private long first, last;
    private int frames;
    double turn;

    ShotLock(Calibration c) {
        this.c = c;
        aim =
                new HorizontalAimController(
                        AIM_KP,
                        AIM_MIN_TURN,
                        AIM_MAX_TURN,
                        AIM_TOLERANCE_RADIANS,
                        c.aimOffsetRad,
                        MAX_TARGET_AGE_NANOS);
    }

    void reset() {
        id = "";
        frames = 0;
        last = 0;
        turn = 0;
    }

    boolean update(TargetObservation t, long now, boolean still) {
        if (!aim.hasTarget(t, now)
                || !("RED SCORING".equals(t.identity) || "RED AUDIENCE".equals(t.identity))
                || !Double.isFinite(t.rangeMeters)
                || t.rangeMeters < c.minRangeMeters
                || t.rangeMeters > c.maxRangeMeters
                || t.timestampNanos <= 0) {
            reset();
            return false;
        }
        if (!id.equals(t.identity)
                || t.timestampNanos < last
                || t.timestampNanos - last > MAX_TARGET_AGE_NANOS) reset();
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
        return frames >= 3 && last - first >= 150000000;
    }
}
