package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;

/** Single-use, relative diagnostic motion. Positive yaw is counterclockwise. */
abstract class MotionPrimitive {
    private final int[] prior = new int[3];
    final int[] travel = new int[3], checkpoint = new int[3];
    private long last;
    long start, stillSince, checkTime;
    private boolean initialized;
    boolean braking, settled;
    int sign;
    double angularRate;
    boolean done, ready;
    double position, speed, yaw, turn;
    String state = "Release controls, wait still, then hold LB+RB + up/down";

    WheelSpeeds end(String reason) {
        done = true;
        state = reason;
        return WheelSpeeds.STOP;
    }

    final WheelSpeeds step(long now, int[] ticks, double heading, int request) {
        if (done) return WheelSpeeds.STOP;
        if (ticks == null || ticks.length != 3 || !Double.isFinite(heading))
            return end("Invalid sensors");
        if (!initialized) {
            System.arraycopy(ticks, 0, prior, 0, prior.length);
            last = stillSince = now;
            yaw = heading;
            initialized = true;
            return WheelSpeeds.STOP;
        }
        double dt = (now - last) * 1e-9;
        last = now;
        double dh = AngleMath.normalizeRadians(heading - yaw);
        yaw = heading;
        if (dt <= 0 || dt > .1 || Math.abs(dh) > 5 * dt + .015)
            return end("Loop gap or IMU jump");
        if (Math.abs(dh) > .002) stillSince = now;
        int pairDelta = 0;
        for (int i = 0; i < prior.length; i++) {
            int delta = ticks[i] - prior[i];
            prior[i] = ticks[i];
            if (Math.abs((long) delta) > 2800 * dt + 2) return end("Encoder jump " + i);
            if (i == 0) pairDelta += delta;
            if (i == 2) pairDelta -= delta;
            if (delta != 0) stillSince = now;
            if (sign != 0) travel[i] += delta;
        }
        if (Math.abs(pairDelta) > 1500 * dt + 4) return end("FL/RL rate mismatch");
        if (sign == 0) {
            ready = now - stillSince >= 250_000_000L;
            state = ready ? "Ready: hold LB+RB + up/down" : "Release controls and wait still";
            if (request == 0) return WheelSpeeds.STOP;
            if (!ready || Math.abs(request) != 1) return end("Invalid start");
            sign = request;
            start = checkTime = now;
            state = "Drive";
        } else {
            if (request != sign) return end("Operator abort");
            turn += dh;
            angularRate += dt / (.07 + dt) * (dh / dt - angularRate);
        }
        return control(now, dt);
    }

    final WheelSpeeds settle(boolean withinTolerance) {
        settled = withinTolerance;
        return end(settled ? "Settled" : "Outside provisional tolerance");
    }

    abstract WheelSpeeds control(long now, double dt);

    static final class Straight extends MotionPrimitive {
        static final int TARGET = 400;

        @Override
        WheelSpeeds control(long now, double dt) {
            double old = position;
            position = (travel[0] + 2.0 * travel[1] + travel[2]) / 4;
            speed += dt / (.07 + dt) * ((position - old) / dt - speed);
            double remaining = TARGET - sign * position;
            if (now - start >= 4_000_000_000L || remaining < -100) return end("Travel limit");
            if (Math.abs(turn) > Math.toRadians(10)) return end("Heading limit");
            if (Math.abs(travel[0] - travel[2]) > 60) return end("FL/RL mismatch");
            for (int n : travel) if (sign * n < -5) return end("Reversed encoder");
            if (!braking && now - checkTime >= (checkTime == start ? 600_000_000L : 400_000_000L)) {
                for (int i = 0; i < travel.length; i++) {
                    int motion = sign * (travel[i] - checkpoint[i]);
                    if (motion < 2) return end("Stall or reversed encoder " + i);
                    checkpoint[i] = travel[i];
                }
                checkTime = now;
            }
            double v = Math.max(0, sign * speed);
            double brakeDistance = v * v / (2 * 1700) + .05 * v;
            if (!braking && remaining <= Math.max(4, brakeDistance)) {
                braking = true;
                stillSince = now;
                state = "Settling";
            }
            if (braking) {
                if (now - stillSince >= 250_000_000L)
                    return settle(Math.abs(remaining) <= 40 && Math.abs(turn) <= Math.toRadians(3));
                return WheelSpeeds.STOP;
            }
            double ramp = (now - start) * 1e-9 * .75;
            double power = Math.min(ramp, Math.min(.30, .18 + remaining * .001));
            double correction = Math.max(-.05, Math.min(.05, .7 * turn));
            correction = Math.copySign(Math.min(Math.abs(correction), power / 3), correction);
            return AutoDrive.mix(sign * Math.min(power, .30 - Math.abs(correction)), correction);
        }
    }

    static final class Turn extends MotionPrimitive {
        static final double TURN_MAX_POWER = .90;
        private static final long STARTUP_TIMEOUT_NS = 1_500_000_000L;
        private static final long RESPONSE_NS = 550_000_000L;
        final double angle;
        double demand;
        private double checkpointYaw, power;
        private boolean moving, watching;

        String watchdog() {
            if (moving) return "RUNNING";
            return watching ? "CHECKING" : "RAMP";
        }

        Turn(double magnitudeRadians) {
            if (!(magnitudeRadians > 0 && magnitudeRadians <= Math.PI))
                throw new IllegalArgumentException("Turn magnitude must be in (0, pi]");
            angle = magnitudeRadians;
        }

        @Override
        WheelSpeeds control(long now, double dt) {
            double remaining = angle - sign * turn;
            if (now - start >= (angle > Math.PI / 2 ? 8_000_000_000L : 6_000_000_000L)) return end("Turn timeout");
            if (sign * turn < -.07 || remaining < -.18) return end("Turn direction or overshoot");
            int missing = -1;
            boolean wheelResponse = false;
            for (int i = 0; i < travel.length; i++) {
                int direction = i == 1 ? sign : -sign;
                if (direction * travel[i] < -5) return end("Reversed encoder " + i);
                if (direction * (travel[i] - checkpoint[i]) < 2) missing = i;
                if (direction * travel[i] > 12) wheelResponse = true;
            }
            boolean yawResponse = sign * (turn - checkpointYaw) >= .01;
            if (!moving) {
                if (now - start >= STARTUP_TIMEOUT_NS) return end("Turn startup timeout");
                // Give the ramp a chance to overcome friction. Start earlier on partial motion.
                if (!watching && (power >= .50 || yawResponse || wheelResponse)) {
                    watching = true;
                    checkTime = now;
                }
                if (yawResponse && missing < 0) {
                    moving = true;
                    checkpoint(now);
                } else if (watching && now - checkTime >= RESPONSE_NS) {
                    return end(!yawResponse ? "No IMU turn response" : "Stall or reversed encoder " + missing);
                }
            } else if (!braking && now - checkTime >= 400_000_000L) {
                if (!yawResponse) return end("No IMU turn response");
                if (missing >= 0) return end("Stall or reversed encoder " + missing);
                checkpoint(now);
            }

            // Provisional rad/s profile. Slow down at 1.5 rad/s² and allow for brake lag.
            double rate = sign * angularRate;
            double lead = Math.min(Math.toRadians(2.5), .015 + .06 * Math.max(0, rate));
            if (!braking && remaining <= lead) {
                braking = true;
                stillSince = now;
                state = "Settling";
            }
            if (braking) {
                demand = power = 0;
                if (!moving) return end("Unverified turn response");
                if (now - stillSince >= 250_000_000L && Math.abs(rate) < .05)
                    return settle(Math.abs(remaining) <= Math.toRadians(3));
                return WheelSpeeds.STOP;
            }
            double desired = Math.min(1.05, Math.sqrt(2 * 1.5 * remaining));
            demand += Math.max(-1.5 * dt, Math.min(1.8 * dt, desired - demand));
            // Provisional friction compensation. Discard the startup boost on breakaway.
            boolean breakaway = !moving && !wheelResponse && !yawResponse;
            double boost = !breakaway ? 0 : Math.min(.40, .45 * (now - start) * 1e-9);
            double effort = .20 + boost + .16 * demand + .22 * (demand - rate);
            double cap = Math.min(TURN_MAX_POWER, .22 + .75 * remaining);
            cap = Math.min(cap, Math.max(0, TURN_MAX_POWER - .40 * Math.max(0, rate)));
            if (!breakaway) cap = Math.min(cap, .55);
            power += Math.max(-1.8 * dt, Math.min(dt, effort - power));
            power = Math.max(0, Math.min(cap, Math.min(power, (now - start) * 1e-9)));
            return AutoDrive.mix(0, -sign * power);
        }

        private void checkpoint(long now) {
            checkpointYaw = turn;
            System.arraycopy(travel, 0, checkpoint, 0, travel.length);
            checkTime = now;
        }
    }
}
