package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.LEGACY_SPINUP_MS;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;

import org.firstinspires.ftc.teamcode.control.HorizontalAimController;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;

/** Single-use timed RED route. All timestamps are monotonic nanoseconds. */
final class TimedRoute {
    static final long DEADLINE_MS = 29000, PARK_MS = 16000; // Hub 1797712154472: 15701 ms
    static final long CUTOFF_MS = DEADLINE_MS - PARK_MS;
    static final int LINE_BRAKE_MS = 450, TURN_BRAKE_MS = 300;
    private static final long MS = 1_000_000L;

    // V1 estimates from the powered intervals in docs/timed-auto.md.
    // Forward or CCW is positive. Keep yaw continuous across the rear pivot.
    enum Phase {
        DRIVE_P1( .64, 1170, 90.5613),          // (58.7151, 29.1077)
        REAR_TURN(.58, 6000, 360 - 89.4387),
        AIM, SPINUP, FEED,
        DEPART(   .60, 3100, 154.755 + 180),
        DRIVE_P2(-.63, 1480, 154.755 + 180),   // (32.6338, 41.4057), reverse
        CORNER(  -.60, 2700, 111.1808 + 180),
        PARK(    -.60, 2400, 111.1808 + 180),  // (10.9649, 97.3269), reverse
        COMPLETE, ABORT;

        final double power, heading;
        final int driveMs;
        Phase() { this(0, 0, 0); }
        Phase(double power, int driveMs, double heading) {
            this.power = power;
            this.driveMs = driveMs;
            this.heading = heading;
        }

        boolean turn() { return this == REAR_TURN || this == DEPART || this == CORNER; }
        boolean tracking() { return this == AIM || this == SPINUP || this == FEED; }
        boolean spinning() { return this == SPINUP || this == FEED; }
    }

    static final int AIM_MS = 2200, FEED_MS = 2200;
    private final HorizontalAimController aim = new HorizontalAimController(AIM_KP, .55, .85,
            AIM_TOLERANCE_RADIANS, AIM_BEARING_OFFSET_RADIANS, MAX_TARGET_AGE_NANOS);
    private static final int NEAR_PULSE_MS = 80, FAR_PULSE_MS = 180, AIM_BRAKE_MS = 120;
    private long pulseStart, observeAfter;
    private final long start;
    private long since, last, brakeAt, lastFrame, lastDriven;
    private double previousYaw, phaseHeading = 90;
    private final int[] previous = new int[3], checkpoint = new int[3];
    private long watching;
    private double watchHeading;

    Phase phase = DRIVE_P1;
    double heading = 90; // START (58.924, 7.7911)
    WheelSpeeds wheels = WheelSpeeds.STOP;
    TargetObservation target = TargetObservation.NONE;
    String reason = "";

    TimedRoute(long now) { start = since = now; }
    long elapsed(long now) { return (now - start) / MS; }
    boolean done() { return phase == ABORT || phase == COMPLETE; }

    void abort(String why) {
        wheels = WheelSpeeds.STOP;
        phase = ABORT;
        reason = why;
    }

    private void enter(Phase next, long now) {
        wheels = WheelSpeeds.STOP;
        phase = next;
        since = now;
        phaseHeading = heading;
        brakeAt = watching = 0;
    }

    void depart(long now, String why) {
        reason = why;
        // When a tag disappears mid-turn, brake before the departure ramp.
        enter(DEPART, lastDriven == 0 ? now : Math.max(now, lastDriven + TURN_BRAKE_MS * MS));
    }

    void step(long now, int[] ticks, double yaw, TargetObservation raw, boolean ready) {
        if (done()) return;
        if (now < start || elapsed(now) >= DEADLINE_MS) { abort("Deadline"); return; }
        if (!sensors(now, ticks, yaw)) return;
        last = now;
        long age = (now - since) / MS;
        if (phase.tracking()) {
            score(now, age, raw, ready);
        } else {
            move(now, age);
        }
    }

    private void move(long now, long age) {
        boolean turn = phase.turn();
        double error = phase.heading - heading;
        double sign = Math.signum(phase.power);
        if (now < since) return;
        if (turn && sign * (heading - phaseHeading) < -6) { abort("Wrong turn direction"); return; }
        if (!turn && Math.abs(error) > 18) { abort("Unsafe line heading"); return; }
        if (brakeAt == 0 && (age >= phase.driveMs || turn && sign * error <= 2.5))
            brakeAt = now;
        if (brakeAt != 0) {
            wheels = WheelSpeeds.STOP;
            if (now - brakeAt < (turn ? TURN_BRAKE_MS : LINE_BRAKE_MS) * MS) return;
            // Gross heading fault only. No trim, retry or encoder settling test.
            if (Math.abs(error) > 18) { abort("Unsafe turn heading"); return; }
            switch (phase) {
                case DRIVE_P1: enter(REAR_TURN, now); break;
                case REAR_TURN: enter(AIM, now); break;
                case DEPART: enter(DRIVE_P2, now); break;
                case DRIVE_P2: enter(CORNER, now); break;
                case CORNER: enter(PARK, now); break;
                case PARK: enter(COMPLETE, now); break;
                default: abort("Invalid phase");
            }
            return;
        }
        if (turn) {
            double cap = Math.min(Math.abs(phase.power), .39 + .01 * Math.abs(error));
            wheels = AutoDrive.mix(0, -sign * Math.min(cap, age * .001));
        } else {
            double ramp = Math.min(1, age / 460.0);
            double taper = Math.min(1, .5 + (phase.driveMs - age) / 600.0);
            double power = Math.abs(phase.power) * Math.min(ramp, taper);
            double steer = Math.copySign(Math.min(.05, Math.abs(error) * .012), error);
            steer = Math.copySign(Math.min(Math.abs(steer), power / 3), steer);
            wheels = AutoDrive.mix(sign * (power - Math.abs(steer)), -steer);
        }
    }

    private void score(long now, long age, TargetObservation raw, boolean ready) {
        double previousTurn = wheels.frontLeft;
        wheels = WheelSpeeds.STOP;
        long left = CUTOFF_MS - elapsed(now);
        // Allow one full watchdog interval for the final zero commands.
        if (left <= 100) { depart(now, "Park reserve"); return; }
        if (phase == AIM && (age >= AIM_MS || left < LEGACY_SPINUP_MS + 300)) {
            depart(now, "Aim timeout or park reserve");
            return;
        }
        target = VisionMount.previousCamera(raw);
        boolean valid = "RED SCORING".equals(target.identity) && aim.hasTarget(target, now)
                && target.timestampNanos >= lastFrame && target.timestampNanos > 0
                && raw.rangeMeters >= .3 && raw.rangeMeters <= 5
                && target.rangeMeters >= .3 && target.rangeMeters <= 5
                && Math.abs(target.bearingRadians) <= Math.toRadians(20);
        if (!valid || phase == AIM && target.timestampNanos <= since) {
            if (phase != AIM || lastFrame != 0) depart(now, "Target lost or unsafe");
            return;
        }
        lastFrame = target.timestampNanos;
        if (phase == AIM) {
            if (Math.abs(heading - phaseHeading) > 20) { depart(now, "Aim travel limit"); return; }
            double turn = aim.calculate(target, now);
            // Stop on alignment, reversal or pulse expiry. Only a frame captured
            // after braking may authorize the next pulse or shooter start.
            double error = Math.abs(target.bearingRadians - AIM_BEARING_OFFSET_RADIANS);
            int pulseMs = error <= Math.toRadians(7) ? NEAR_PULSE_MS : FAR_PULSE_MS;
            if (previousTurn != 0 && (turn * previousTurn <= 0 || now - pulseStart >= pulseMs * MS)) {
                lastDriven = now;
                observeAfter = now + AIM_BRAKE_MS * MS;
                return;
            }
            if (lastFrame <= observeAfter) return;
            if (turn == 0) {
                enter(SPINUP, now);
                return;
            }
            if (previousTurn == 0) pulseStart = now;
            lastDriven = now;
            wheels = AutoDrive.mix(0, turn);
        } else if (!aim.isAligned(target, now) || Math.abs(heading - phaseHeading) > 3) {
            depart(now, "Alignment lost");
        } else if (phase == SPINUP) {
            if (ready && lastFrame >= since + LEGACY_SPINUP_MS * MS) enter(FEED, now);
        } else if (!ready || age >= FEED_MS) {
            depart(now, ready ? "Feed complete" : "Feed interlock");
        }
    }

    // Three working encoder channels. No distance or rest condition advances a phase.
    private boolean sensors(long now, int[] ticks, double yaw) {
        if (ticks == null || ticks.length != 3 || !Double.isFinite(yaw)) {
            abort("Drive sensors");
            return false;
        }
        if (last != 0) {
            double dt = (now - last) * 1e-9;
            double dh = AngleMath.normalizeRadians(yaw - previousYaw);
            if (dt <= 0 || dt > .1 || Math.abs(dh) > 5 * dt + .015) {
                abort("Loop gap or IMU jump");
                return false;
            }
            heading += Math.toDegrees(dh);
            for (int i = 0; i < 3; i++) {
                if (Math.abs((long)(ticks[i] - previous[i])) > 2800 * dt + 2) {
                    abort("Encoder jump " + i);
                    return false;
                }
            }
        }
        previousYaw = yaw;
        System.arraycopy(ticks, 0, previous, 0, 3);
        if (Math.min(Math.abs(wheels.frontLeft), Math.abs(wheels.frontRight)) < .30) {
            watching = 0;
        } else if (watching == 0) {
            watching = now;
            watchHeading = heading;
            System.arraycopy(ticks, 0, checkpoint, 0, 3);
        } else {
            // A brief AIM pulse has no encoder progress requirement. On a
            // sustained navigation command, corroborate a stopped chassis
            // across the working encoders and IMU before declaring a stall.
            boolean due = phase != AIM && now - watching >= 800 * MS;
            boolean stalled = true;
            for (int i = 0; i < 3; i++) {
                double power = i == 1 ? wheels.frontRight : wheels.frontLeft;
                double progress = Math.signum(power) * (ticks[i] - checkpoint[i]);
                if (Math.abs(progress) >= 3) stalled = false;
                if (progress < -20) {
                    abort("Reversed wheel " + i);
                    return false;
                }
            }
            if (phase == AIM && (heading - watchHeading) * Math.signum(wheels.frontLeft) > 4) {
                abort("Wrong aim direction");
                return false;
            }
            if (due && (stalled || phase.turn()) && Math.abs(heading - watchHeading) < .5) {
                abort(stalled ? "Drive stalled" : "No IMU response");
                return false;
            }
            if (due) watching = 0;
        }
        return true;
    }
}
