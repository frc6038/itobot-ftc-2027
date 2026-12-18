package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import org.firstinspires.ftc.teamcode.localization.*;

/** Field +x right, +y away from RED start wall. CCW from +x. SDK direction-adjusted counts. */
public final class EncoderPose implements Localizer {
    private Pose2d pose;
    private int[] last;
    private double yaw;
    private long time;
    final double forward, lateral, maxTicks;
    double vx, vy, omega, total;
    boolean valid;

    public EncoderPose(
            Pose2d origin,
            double forwardMetersPerTick,
            double lateralMetersPerTick,
            double maxTicksPerSec) {
        pose = origin;
        forward = forwardMetersPerTick;
        lateral = lateralMetersPerTick;
        maxTicks = maxTicksPerSec;
        valid =
                forward > 0
                        && lateral > 0
                        && maxTicks > 0
                        && Double.isFinite(
                                forward
                                        + lateral
                                        + maxTicks
                                        + origin.xMeters
                                        + origin.yMeters
                                        + origin.headingRadians);
    }

    public Pose2d getPose() {
        return pose;
    }

    public void setPose(Pose2d p) {
        throw new UnsupportedOperationException("Start pose only");
    }

    public void sample(long ns, int[] ticks, double imu) {
        if (!valid || ticks == null || ticks.length != 4 || !Double.isFinite(imu)) {
            valid = false;
            return;
        }
        if (last != null) {
            double dt = (ns - time) * 1e-9;
            double dh = normalizeRadians(imu - yaw);
            if (dt <= 0 || dt > .5 || Math.abs(dh) > Math.PI / 2) {
                valid = false;
                return;
            }
            double f = 0, s = 0;
            for (int i = 0; i < 4; i++) {
                // int subtraction intentionally preserves rollover of the SDK's signed counter.
                double delta = ticks[i] - last[i];
                if (Math.abs(delta) > maxTicks * dt + 2) {
                    valid = false;
                    return;
                }
                f += delta * forward / 4;
                s += (i == 0 || i == 3 ? delta : -delta) * lateral / 4;
            }
            double h = pose.headingRadians + dh / 2;
            double dx = f * Math.cos(h) + s * Math.sin(h), dy = f * Math.sin(h) - s * Math.cos(h);
            vx = dx / dt;
            vy = dy / dt;
            omega = dh / dt;
            if (!Double.isFinite(dx + dy + vx + vy + omega)) {
                valid = false;
                return;
            }
            total += dh;
            pose = new Pose2d(pose.xMeters + dx, pose.yMeters + dy, pose.headingRadians + dh);
        }
        last = ticks.clone();
        yaw = imu;
        time = ns;
    }
}
