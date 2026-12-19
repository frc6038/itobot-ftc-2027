package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.*;

/** Right encoder only. Shaft motion cannot establish individual motor health. */
public final class SpeedGate {
    final double target;
    double speed, peak;
    public boolean ready, responsive, recovering;
    public String fault = "";
    long readyMs, recoveryMs;
    private long started, stable, off, last;
    private int position, origin;
    private boolean competition, negativeSample;
    private boolean active, regulated, reached;

    SpeedGate(double target) {
        this.target = target;
    }

    static double flywheelRpm(double ticksPerSec, double countsPerRev) {
        return countsPerRev > 0 && Double.isFinite(countsPerRev) && Double.isFinite(ticksPerSec)
                ? 60 * ticksPerSec / countsPerRev
                : Double.NaN;
    }

    static boolean validTarget(double tps) {
        return tps >= 1 && tps <= 32767;
    }

    void start(long ms, int ticks, boolean regulated) {
        start(ms, ticks, regulated, false, 0);
    }

    void start(long ms, int ticks, boolean regulated, boolean competition, double initialSpeed) {
        stop();
        this.competition = competition;
        negativeSample = initialSpeed < 0;
        origin = ticks;
        if (!fault.isEmpty()) return;
        if (regulated && !validTarget(target)) {
            fail("Invalid shaft target");
            return;
        }
        this.regulated = regulated;
        readyMs = recoveryMs = 0;
        peak = speed = 0;
        started = last = off = ms;
        position = ticks;
        active = true;
        reached = false;
        stable = -1;
    }

    void sample(long ms, double tps, int ticks) {
        if (!active) return;
        if (ms <= last || !fresh(ms)) {
            fail("Feedback gap/clock");
            return;
        }
        last = ms;
        speed = tps;
        int delta = ticks - position; // Signed counter rollover.
        position = ticks;
        // 405ad36 reported 0 -> 1 -> 0 counts before breakaway. A single
        // positive count must not arm the running-shaft stall interlock.
        boolean starting = competition && !responsive;
        int travel = ticks - origin;
        boolean reverse = tps < 0 || delta < 0;
        boolean jitter = starting && !negativeSample && travel >= -1 && travel <= 1
                && delta >= -1 && tps >= -20 && tps <= 20;
        if (!Double.isFinite(tps) || (reverse && !jitter)) {
            fail("Invalid/reversed right encoder");
            return;
        }
        negativeSample = reverse;
        peak = Math.max(peak, tps);
        if (regulated && tps > 1.15 * target) {
            fail("Shaft overspeed");
            return;
        }
        // First motion must be observed before the deadline, even across a delayed loop.
        if (!responsive && ms - started >= RESPONSE_MS) {
            fail("Right encoder startup timeout");
            return;
        }
        if (starting && (travel < 3 || tps < 100 || delta <= 0)) return;
        if (delta == 0 || tps == 0) {
            if (responsive) fail("Right encoder lost/stalled");
            return;
        }
        responsive = true;
        if (!regulated) return;
        double error = Math.abs(tps - target);
        if (error > target * (ready ? RECOVERY : TOLERANCE)) {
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
        if (!ready && ms - off >= TRACKING_MS) fail("Tracking timeout: voltage/load/target");
    }

    boolean fresh(long ms) {
        return active && ms >= last && ms - last < MAX_SAMPLE_GAP_MS;
    }

    boolean permit(boolean request, long ms) {
        return request && regulated && fresh(ms) && responsive && ready && fault.isEmpty();
    }

    void fail(String reason) {
        if (fault.isEmpty()) fault = reason;
        stop();
    }

    void stop() {
        active = ready = responsive = recovering = false;
    }
}
