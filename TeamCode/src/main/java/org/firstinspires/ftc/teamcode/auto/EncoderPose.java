package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.*;

/** Body +forward, field yaw CCW from +X. All distances here are metres. */
public final class EncoderPose implements Localizer {
    private final Calibration c;
    final Calibration.Layout layout;
    private Pose2d pose;
    private final int[] last, sign, startTicks;
    private final long[] demandStart;
    private final double[] meters;
    private boolean initialized;
    private long time, residualSince = -1;
    private double yaw;
    double vx, vy, omega, forwardMps, pairMps, yawResidual, wheelOmega, dt;
    boolean valid, unexpected;
    String fault = "";
    private static final String[] NAMES = {"FL", "FR", "RL", "RR"};

    EncoderPose(Pose2d origin, Calibration c) {
        this.c = c;
        layout = c.layout;
        pose = origin;
        int n = layout == null ? 0 : layout.count;
        last = new int[n];
        sign = new int[n];
        startTicks = new int[n];
        demandStart = new long[n];
        meters = new double[n];
        if (!c.odometryReady()
                || origin == null
                || !Double.isFinite(origin.xMeters + origin.yMeters + origin.headingRadians))
            fail("Missing odometry calibration or invalid origin");
    }

    public Pose2d getPose() {
        return pose;
    }

    public void setPose(Pose2d ignored) {
        throw new UnsupportedOperationException("Start pose only");
    }

    private void fail(String why) {
        fault = why;
        valid = false;
    }

    static double sinc(double v) {
        return Math.abs(v) < 1e-4 ? 1 - v * v / 6 + v * v * v * v / 120 : Math.sin(v) / v;
    }

    void sample(long ns, int[] ticks, double imu) {
        sample(ns, ticks, imu, WheelSpeeds.STOP);
    }

    void sample(long ns, int[] ticks, double imu, WheelSpeeds previous) {
        if (!fault.isEmpty()) return;
        if (ticks == null || ticks.length < last.length || !Double.isFinite(imu)) {
            fail("Missing encoder data or invalid IMU");
            return;
        }
        AutoDrive.check(previous);
        if (initialized) {
            dt = (ns - time) * 1e-9;
            double dh = normalizeRadians(imu - yaw);
            if (!(dt > 0 && dt <= .5)) {
                fail("Non-monotonic or stale odometry sample");
                return;
            }
            if (Math.abs(dh) > Math.PI / 2 || Math.abs(dh) > c.maxYawRate * dt) {
                fail("IMU discontinuity");
                return;
            }
            unexpected = false;
            for (int i = 0; i < last.length; i++) {
                int delta = ticks[i] - last[i]; // Deliberate 32-bit wrap.
                if (Math.abs((long) delta) > c.maxTicksPerSecond * dt + 2) {
                    fail("Implausible ticks " + NAMES[i]);
                    return;
                }
                meters[i] = delta * c.forwardMetersPerTick * c.scale[i];
                double power = i % 2 == 0 ? previous.frontLeft : previous.frontRight;
                if (power == 0 && Math.abs((long) delta) > 1) unexpected = true;
                int direction = Math.abs(power) < c.stallPower ? 0 : (int) Math.signum(power);
                if (direction == 0 || direction != sign[i]) {
                    sign[i] = direction;
                    demandStart[i] = ns;
                    startTicks[i] = ticks[i];
                } else if (ns - demandStart[i] >= 400000000L) {
                    long motion = (long) (ticks[i] - startTicks[i]) * direction;
                    if (motion < 2) {
                        fail(
                                (motion <= -2 ? "Encoder reversed " : "Encoder stopped/noisy ")
                                        + NAMES[i]);
                        return;
                    }
                    demandStart[i] = ns;
                    startTicks[i] = ticks[i];
                }
            }
            double left = (meters[0] + meters[2]) / 2;
            double right = last.length == 3 ? meters[1] : (meters[1] + meters[3]) / 2;
            pairMps = (meters[0] - meters[2]) / dt;
            wheelOmega = (right - left) / c.trackMeters / dt;
            omega = dh / dt;
            yawResidual = wheelOmega - omega;
            boolean mismatch =
                    Math.abs(pairMps) > c.maxPairMps
                            || Math.abs(yawResidual) > c.maxYawResidual
                            || last.length == 4
                                    && Math.abs(meters[1] - meters[3]) / dt > c.maxPairMps;
            if (!mismatch) residualSince = -1;
            else if (residualSince == -1) residualSince = ns;
            else if (ns - residualSince >= 400000000L) {
                fail("Persistent wheel/IMU disagreement: check FL binding, slip and scales");
                return;
            }

            double ds = (left + right) / 2, mid = pose.headingRadians + dh / 2;
            double chord = ds * sinc(dh / 2),
                    dx = chord * Math.cos(mid),
                    dy = chord * Math.sin(mid);
            vx = dx / dt;
            vy = dy / dt;
            forwardMps = ds / dt;
            if (!Double.isFinite(
                    vx
                            + vy
                            + omega
                            + forwardMps
                            + pairMps
                            + yawResidual
                            + pose.xMeters
                            + dx
                            + pose.yMeters
                            + dy)) {
                fail("Non-finite pose");
                return;
            }
            pose = new Pose2d(pose.xMeters + dx, pose.yMeters + dy, pose.headingRadians + dh);
        }
        System.arraycopy(ticks, 0, last, 0, last.length);
        time = ns;
        yaw = imu;
        initialized = valid = true;
    }
}
