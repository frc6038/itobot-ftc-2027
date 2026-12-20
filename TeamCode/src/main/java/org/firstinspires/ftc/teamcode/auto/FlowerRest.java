package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

/** Continuous quiet evidence for the diagnostic only. Never infer rest from a STOP command. */
final class FlowerRest {
    private final int[] previous = new int[3];
    private double anchor, yaw;
    private long since, last;
    double peakTicksPerSecond;
    boolean quiet;

    void sample(long now, int[] ticks, double heading, double rate, boolean powered) {
        if (ticks == null || ticks.length != 3 || !Double.isFinite(heading))
            throw new IllegalStateException("Drive sensors");
        double dt = (now-last)*1e-9;
        boolean reset = powered || last == 0 || !(Math.abs(rate) < .05)
                || Math.abs(normalizeRadians(heading-anchor)) > .005;
        peakTicksPerSecond = 0;
        if (last != 0) {
            if (dt <= 0 || dt > .1 || Math.abs(normalizeRadians(heading-yaw)) > 5*dt+.015)
                throw new IllegalStateException("IMU jump or loop gap");
            for (int i=0; i<3; i++) {
                long delta = Math.abs((long)(ticks[i]-previous[i]));
                if (delta > 2800*dt+2) throw new IllegalStateException("Encoder jump");
                peakTicksPerSecond = Math.max(peakTicksPerSecond,delta/dt);
                reset |= delta != 0;
            }
        }
        if (reset) {
            anchor = heading;
            since = now;
        }
        quiet = now-since >= 250_000_000L;
        last = now;
        yaw = heading;
        System.arraycopy(ticks,0,previous,0,3);
    }
}
