package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;

/** Millisecond monotonic clock. Native hub controllers own the regulation loops. */
public final class SpeedGate {
    public final double leftTarget, rightTarget;
    public double left, right;
    public boolean ready, responsive, recovering;
    public String fault = "";
    public long readyMs, recoveryMs;
    public double peakL, peakR;
    private long started;
    private long stable = -1, off, leftMoved, rightMoved, last;
    private int lp, rp;
    private boolean active, reached;

    public SpeedGate(double l, double r) {
        leftTarget = l;
        rightTarget = r;
    }

    // Ratios are input revolutions per output revolution. Use unity for a direct stage.
    public static double ticksPerSecond(
            double flywheelRpm, double countsPerMotorRev, double gearbox, double outputToFlywheel) {
        if (!positive(countsPerMotorRev)
                || !positive(gearbox)
                || !positive(outputToFlywheel)
                || !positive(flywheelRpm)) throw new IllegalArgumentException();
        return flywheelRpm * outputToFlywheel * gearbox * countsPerMotorRev / 60;
    }

    public static double flywheelRpm(double ticksPerSec, double ticksPerFlywheelRev) {
        return positive(ticksPerFlywheelRev) && Double.isFinite(ticksPerSec)
                ? 60 * ticksPerSec / ticksPerFlywheelRev
                : Double.NaN;
    }

    public static boolean validTarget(double tps) {
        return tps >= 1 && tps <= 32767;
    }

    private static boolean positive(double x) {
        return Double.isFinite(x) && x > 0;
    }

    public void start(long ms, int l, int r) {
        if (!validTarget(leftTarget) || !validTarget(rightTarget)) {
            fail("Unconfigured or invalid ticks/s");
            return;
        }
        if (!fault.isEmpty()) return;
        readyMs = recoveryMs = 0;
        peakL = peakR = 0;
        ready = false;
        started = last = leftMoved = rightMoved = off = ms;
        lp = l;
        rp = r;
        active = true;
        reached = false;
        stable = -1;
    }

    public void sample(long ms, double l, double r, int posL, int posR) {
        if (!active) return;
        left = l;
        right = r;
        if (ms < last || ms - last >= RESPONSE_MS) {
            fail("Feedback gap");
            return;
        }
        last = ms;
        if (!Double.isFinite(l) || !Double.isFinite(r) || l < 0 || r < 0) {
            fail("Invalid/reversed encoder");
            return;
        }
        peakL = Math.max(l, peakL);
        peakR = Math.max(r, peakR);
        if (ms - leftMoved >= RESPONSE_MS || ms - rightMoved >= RESPONSE_MS) {
            fail("No encoder response");
            return;
        }
        boolean movedL = posL != lp, movedR = posR != rp;
        if (posL - lp < 0 || posR - rp < 0) {
            fail("Encoder position reversed");
            return;
        }
        if (l > 1.15 * leftTarget || r > 1.15 * rightTarget) {
            fail("Overspeed");
            return;
        }
        if (posL != lp) {
            lp = posL;
            leftMoved = ms;
        }
        if (posR != rp) {
            rp = posR;
            rightMoved = ms;
        }
        responsive = l > 0 && r > 0 && movedL && movedR;
        double error = Math.max(Math.abs(l / leftTarget - 1), Math.abs(r / rightTarget - 1));
        if (!responsive || error > (ready ? RECOVERY : TOLERANCE)) {
            if (ready) off = ms;
            ready = false;
            stable = -1;
        } else {
            if (stable < 0) stable = ms;
            if (ms - stable >= SETTLE_MS) {
                if (!reached) readyMs = ms - started;
                else if (!ready) recoveryMs = ms - off;
                ready = reached = true;
                off = ms;
            }
        }
        recovering = reached && !ready;
        if (!ready && ms - off >= TRACKING_MS) fail("Tracking timeout: check voltage/load/target");
    }

    boolean feedbackFresh(long ms) {
        return ms >= last && ms - last < RESPONSE_MS;
    }

    public boolean permit(boolean request) {
        return request && active && ready && fault.isEmpty();
    }

    public void fail(String reason) {
        if (fault.isEmpty()) fault = reason;
        stop();
    }

    public void stop() {
        active = ready = responsive = recovering = false;
    }
}
