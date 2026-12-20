package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.*;
import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;

import org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase;
import org.firstinspires.ftc.teamcode.control.HorizontalAimController;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;

/** Shared variant controller. Keep sensor checks in the physical robot frame.
 * V3 remains independently runnable. Differential tests guard the frozen profiles. */
final class VariantRoute {
    private static final long MS = 1_000_000L;
    final CompetitionVariant variant;
    private final boolean direct;
    static final long MIRROR_DELAY_MS = 8000;
    private boolean waiting;
    int stage;
    long delayCompleted;
    String state() {
        if (waiting()) return "MIRROR WAIT";
        return path.plan == null || done() ? phase.name() : MirrorPlan.NAMES[stage];
    }
    final VariantPath path;

    static VariantRoute direct(CompetitionVariant variant, long now) {
        return new VariantRoute(variant, now, true, new VariantPath(variant.field, true));
    }

    static VariantRoute fallback(long now) {
        CompetitionVariant red = CompetitionVariant.RED_NORMAL;
        return new VariantRoute(red, now, true, red.path);
    }
    private final HorizontalAimController aim;
    private static final int NEAR_PULSE_MS = 80, FAR_PULSE_MS = 180, AIM_BRAKE_MS = 120;
    private long pulseStart, observeAfter;
    final long start;
    private long since, last, brakeAt, lastFrame, lastDriven;
    private double previousYaw, phaseHeading;
    private final int[] previous = new int[3], checkpoint = new int[3];
    private long watching;
    private double watchHeading;

    Phase phase = DRIVE_P1;
    double heading;
    WheelSpeeds wheels = WheelSpeeds.STOP;
    TargetObservation target = TargetObservation.NONE;
    String reason = "";

    VariantRoute(CompetitionVariant variant, long now) {
        this(variant, now, false, variant.path);
    }

    private VariantRoute(CompetitionVariant variant, long now, boolean direct, VariantPath path) {
        this.path = path;
        this.direct = direct;
        this.variant = variant;
        start = since = now;
        waiting = direct && path.mirror;
        heading = phaseHeading = path.plan == null ? variant.field.heading(direct ? 270 : 90) : path.plan.initial;
        aim = direct ? null : new HorizontalAimController(AIM_KP, .55, .85,
                AIM_TOLERANCE_RADIANS, AIM_BEARING_OFFSET_RADIANS, MAX_TARGET_AGE_NANOS);
        if (direct && variant.directScoring()) phase = SPINUP;
        if (!path.reachesLoadingZone()) abort(variant.blockReason());
    }

    long elapsed(long now) { return (now - start) / MS; }
    boolean waiting() { return waiting && !done(); }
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
        if (next != FEED) phaseHeading = heading; // Keep the original scoring heading.
        brakeAt = watching = 0;
    }

    void depart(long now, String why) {
        reason = why;
        // When a tag disappears mid-turn, brake before the departure ramp.
        enter(DEPART, lastDriven == 0 ? now : Math.max(now, lastDriven + TURN_BRAKE_MS * MS));
    }

    // Anchor each timed interval to its successful hardware write.
    void scoringOutputStarted(long now) { since = now; }

    void stepDirect(long now, int[] ticks, double yaw) {
        step(now, ticks, yaw, TargetObservation.NONE);
    }

    void step(long now, int[] ticks, double yaw, TargetObservation raw) {
        if (done()) return;
        if (now < start || elapsed(now) >= DEADLINE_MS) { abort("Deadline"); return; }
        if (!sensors(now, ticks, yaw)) return;
        last = now;
        // Keep the START deadline and sensor history live throughout the hold.
        if (waiting) {
            wheels = WheelSpeeds.STOP;
            if (elapsed(now) < MIRROR_DELAY_MS) return;
            waiting = false;
            delayCompleted = now;
            since = now; // Full DRIVE_P1 ramp even if this loop arrives late.
        }
        long age = (now - since) / MS;
        if (phase == AIM) {
            align(now, age, raw);
        } else if (phase.spinning()) {
            // Direct shooting is stationary at START. Never depart from a displaced launch pose.
            if (direct && (Math.abs(heading - phaseHeading) > 3 || elapsed(now) >= CUTOFF_MS)) {
                abort("Direct shot moved or timed out");
                return;
            }
            // Entering SPINUP latches the verified alignment. No camera dependency.
            if (Math.abs(heading - phaseHeading) > 3) depart(now, "Chassis moved");
            else if (elapsed(now) >= CUTOFF_MS) depart(now, "Park reserve");
            else if (phase == SPINUP && age >= SPINUP_MS) enter(FEED, now);
            else if (phase == FEED && age >= FEED_MS) {
                if (direct) enter(DRIVE_P1, now);
                else depart(now, "Feed complete");
            }
        } else {
            move(now, age);
        }
    }

    private void move(long now, long age) {
        boolean turn = phase.turn();
        boolean reverseFirst = direct && phase == DRIVE_P1;
        // Transform the reversed heading before reflection to keep the continuous IMU branch.
        double targetHeading = reverseFirst ? variant.field.heading(DRIVE_P1.heading + 180) : path.heading(phase);
        MirrorPlan plan = path.plan;
        if (plan != null) {
            // Leave the wall square before applying the small first-line correction.
            targetHeading = stage == 0 && age < 180 ? plan.initial : plan.target(stage);
        }
        double error = targetHeading - heading;
        double sign = reverseFirst ? -1 : Math.signum(path.power(phase));
        if (plan != null) sign = plan.sign(stage);
        int driveMs = plan == null ? path.driveMs(phase) : plan.ms[stage];
        if (now < since) return;
        if (turn && sign * (heading - phaseHeading) < -6) { abort("Wrong turn direction"); return; }
        if (!turn && Math.abs(error) > 18) { abort("Unsafe line heading"); return; }
        if (brakeAt == 0 && (age >= driveMs || turn && sign * error <= 2.5))
            brakeAt = now;
        if (brakeAt != 0) {
            wheels = WheelSpeeds.STOP;
            if (now - brakeAt < (turn ? TURN_BRAKE_MS : LINE_BRAKE_MS) * MS) return;
            // The short mirror corner is smaller than V3's 18-degree gross fault limit.
            double limit = path.mirror && (phase == DEPART || phase == CORNER) ? 5 : 18;
            if (Math.abs(error) > limit) { abort("Unsafe turn heading"); return; }
            if (plan != null) {
                if (stage == MirrorPlan.PHASES.length-1) enter(COMPLETE,now);
                else enter(MirrorPlan.PHASES[++stage],now);
                return;
            }
            switch (phase) {
                case DRIVE_P1: enter(direct ? DEPART : REAR_TURN, now); break;
                case REAR_TURN:
                    if (variant.scoring && path.mirror && !mirrorScoreFits(now))
                        depart(now, "Insufficient scoring time");
                    else enter(variant.scoring ? AIM : DEPART, now);
                    break;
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
            double taper = Math.min(1, .5 + (driveMs - age) / 600.0);
            double power = Math.abs(phase.power) * Math.min(ramp, taper);
            double steer = Math.copySign(Math.min(.05, Math.abs(error) * .012), error);
            steer = Math.copySign(Math.min(Math.abs(steer), power / 3), steer);
            wheels = AutoDrive.mix(sign * (power - Math.abs(steer)), -steer);
        }
    }

    // Leave three 100 ms loop/write margins for spin-up, feed and shutdown.
    // The V3 cutoff already excludes the full 12 s park reserve.
    private boolean mirrorScoreFits(long now) {
        return now - start <= (CUTOFF_MS - SPINUP_MS - FEED_MS - 300) * MS;
    }

    // Recheck after drive STOP and intake I/O, only on the AIM -> SPINUP edge.
    boolean confirmMirrorStart(long now) {
        if (phase != SPINUP) return false;
        if (mirrorScoreFits(now) && target.isFresh(now, MAX_TARGET_AGE_NANOS)) return true;
        depart(now, "Alignment expired or insufficient scoring time");
        return false;
    }

    private void align(long now, long age, TargetObservation raw) {
        double previousTurn = wheels.frontLeft;
        wheels = WheelSpeeds.STOP;
        long left = CUTOFF_MS - elapsed(now);
        if (age >= AIM_MS || left < SPINUP_MS + 300 || (variant.path.mirror && !mirrorScoreFits(now))) {
            depart(now, "Aim timeout or park reserve");
            return;
        }
        target = VisionMount.previousCamera(raw);
        boolean valid = variant.target.equals(target.identity) && aim.hasTarget(target, now)
                && target.timestampNanos >= lastFrame && target.timestampNanos > 0
                && raw.rangeMeters >= .3 && raw.rangeMeters <= 5
                && target.rangeMeters >= .3 && target.rangeMeters <= 5
                && Math.abs(target.bearingRadians) <= Math.toRadians(20);
        if (!valid || target.timestampNanos <= since) {
            if (lastFrame != 0) depart(now, "Target lost or unsafe");
            return;
        }
        lastFrame = target.timestampNanos;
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
