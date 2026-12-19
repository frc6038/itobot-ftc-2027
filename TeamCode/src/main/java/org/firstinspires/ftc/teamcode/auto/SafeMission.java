package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.SafeMission.Stage.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;
import static org.firstinspires.ftc.teamcode.config.RobotConfig.Vision.*;

import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.vision.VisionMount;

import java.util.Arrays;

/** One continuous tick/IMU pose. Only the OpMode commits outputs. */
final class SafeMission {
    enum Mode { DRIVE, ACCEPT, AUTO }
    enum Stage { P1, REAR_TURN, AIM, SETTLE, DEPART, P2, CORNER, PARK, FINAL_HEADING, COMPLETE, ABORT }
    static final Pose[] POINTS = {
        Route.point(58.924, 7.7911, 90.0),
        Route.point(58.7151, 29.1077, 90.5613),
        Route.point(32.6338, 41.4057, 154.755),
        Route.point(10.9649, 97.3269, 111.1808)
    };
    static final double REAR = normalizeRadians(POINTS[1].getHeading() + Math.PI);
    static final long BUDGET = 29000;
    static final double TOL = Math.toRadians(3);

    static Path line(int i) { return new Path(new BezierLine(POINTS[i - 1], POINTS[i])); }

    // Include the final chassis pose. A locally cheaper reverse departure costs more at Point2.
    static double rotation(double heading, boolean reverse2, boolean reverse3) {
        double a = POINTS[2].getHeading() + (reverse2 ? Math.PI : 0);
        double b = POINTS[3].getHeading() + (reverse3 ? Math.PI : 0);
        return Math.abs(normalizeRadians(a - heading)) + Math.abs(normalizeRadians(b - a))
                + (reverse3 ? Math.PI : 0);
    }

    static final class Approval {
        final Calibration c = new Calibration();
        // SAFE-only commissioning values. Replace only from signed-off physical trials.
        boolean feederAloneVerified, forwardRouteVerified, scoringVerified;

        Approval() {
            c.aimOffsetRad = Double.NaN;
            c.minRangeMeters = Double.NaN;
            c.maxRangeMeters = Double.NaN;
            c.pulseMs = 0;
            c.gapMs = 0;
            c.parkMs = 0;
            c.aimVerified = c.parkingVerified = false;
        }

        String veto(Mode mode, int inventory, boolean shaftApproved) {
            if (mode == Mode.DRIVE) return "";
            if (!shaftApproved || !feederAloneVerified || !c.permitted(Mission.Mode.PRELOAD)
                    || Math.abs(c.aimOffsetRad) > Math.toRadians(30))
                return "Check feeder isolation, shaft, axis, range and timing";
            if (inventory < 1 || inventory > Mission.MAX_POLLEN) return "Verify preload count";
            if (mode == Mode.AUTO && (!forwardRouteVerified || !scoringVerified
                    || !c.parkingVerified || c.parkMs <= 0 || c.parkMs >= BUDGET))
                return "Need forward rehearsal, measured park reserve and scoring approval";
            return "";
        }
    }

    final DryRoute route;
    final Mode mode;
    final Calibration c;
    final int inventory;
    final VisionCross vision = new VisionCross(0, VisionCross.Frame.CAMERA,
            VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
    private final ShotLock lock;
    private final long start;
    private final int[] prior = new int[3];
    long departureMs = -1;
    private long last, stillSince, aimStart, pulseStart, nextPulse;
    private double yaw, goal, settledHeading;
    private MotionPrimitive motion;
    private int sign, pairOrigin;
    Stage stage;
    WheelSpeeds output = WheelSpeeds.STOP;
    boolean feed;
    int attempts, pulses;
    String reason = "", scoring = "NONE";

    SafeMission(Mode mode, Approval approval, int inventory, boolean shaftApproved,
                double scale, long start) {
        this.mode = mode;
        this.start = start;
        this.inventory = inventory;
        c = approval.c;
        String veto = approval.veto(mode, inventory, shaftApproved);
        lock = mode == Mode.DRIVE || !veto.isEmpty() ? null : new ShotLock(c);
        route = new DryRoute(scale, mode == Mode.ACCEPT);
        stage = mode == Mode.ACCEPT ? AIM : P1;
        if (!veto.isEmpty()) abort(veto);
        else if (!route.fault.isEmpty()) abort(route.fault);
    }

    String straightStatus() {
        if (!(motion instanceof MotionPrimitive.Straight)) return "";
        return " phase=" + motion.state + " tps=" + motion.speed
                + " signedRemainingTicks=" + route.signedLineTicks();
    }

    boolean done() { return stage == ABORT || stage == COMPLETE; }

    void abort(String why) {
        if (attempts > 0 && pulses < inventory) scoring = "PARTIAL";
        stage = ABORT;
        reason = why;
        feed = false;
        output = WheelSpeeds.STOP;
    }

    long elapsed(long now) { return (now - start) / 1_000_000L; }

    private boolean at(int i) {
        return Math.hypot(route.x - POINTS[i].getX() * Route.IN,
                route.y - POINTS[i].getY() * Route.IN) <= 40 * route.scale;
    }

    private void straight(Stage next) {
        stage = next;
        route.monitorPivot(false);
        sign = 1;
        motion = new MotionPrimitive.Straight(route);
    }

    private void pivot(Stage next, double target) {
        stage = next;
        goal = target;
        pairOrigin = prior[0] - prior[2];
        route.monitorPivot(true);
        double d = normalizeRadians(target - route.heading);
        sign = d > 0 ? 1 : -1;
        motion = Math.abs(d) <= TOL ? null : new MotionPrimitive.Turn(Math.abs(d));
    }

    private void aim(long now, int[] ticks) {
        stage = AIM;
        aimStart = now;
        pairOrigin = prior[0] - prior[2];
        route.monitorPivot(true);
        vision.beginAlignment(now, ticks, route.heading, c.aimOffsetRad);
    }

    void skipScoring(String why) {
        if (stage != AIM) { abort(why); return; }
        output = WheelSpeeds.STOP;
        depart(why);
    }

    private void depart(String why) {
        feed = false;
        scoring = pulses == inventory && pulses > 0 ? "PULSES_COMPLETE"
                : attempts > 0 ? "PARTIAL" : "NONE";
        reason = why;
        if (mode == Mode.ACCEPT) {
            stage = pulses == inventory ? COMPLETE : ABORT;
            return;
        }
        departureMs = elapsed(last);
        stage = SETTLE;
        // A target can disappear in a live turn. Recalculate from the settled heading.
        if (last - stillSince >= 250_000_000L) planDeparture();
    }

    private void planDeparture() {
        if (!at(1) || Math.abs(normalizeRadians(route.heading - REAR)) > Math.toRadians(38)) {
            abort("Invalid departure pose");
            return;
        }
        route.advance();
        pivot(DEPART, POINTS[2].getHeading());
    }

    private void arrived(long now, int[] ticks) {
        if (motion instanceof MotionPrimitive.Straight) {
            if (!at(route.path) || route.remainingTicks() > 40) {
                abort("Endpoint displacement");
                return;
            }
        } else if (Math.abs(normalizeRadians(goal - route.heading)) > TOL
                || !at(stage == FINAL_HEADING ? 3 : stage == CORNER ? 2 : 1)) {
            abort("Pivot pose");
            return;
        }
        switch (stage) {
            case P1: pivot(REAR_TURN, REAR); break;
            case REAR_TURN:
                if (mode == Mode.DRIVE) depart("Drive only");
                else aim(now, ticks);
                break;
            case DEPART: straight(P2); break;
            case P2:
                route.advance();
                pivot(CORNER, POINTS[3].getHeading());
                break;
            case CORNER: straight(PARK); break;
            case PARK: pivot(FINAL_HEADING, POINTS[3].getHeading()); break;
            case FINAL_HEADING: stage = COMPLETE; break;
            default: abort("Invalid transition");
        }
    }

    void step(long now, int[] ticks, double imu, TargetObservation raw, boolean ready, String fault) {
        output = WheelSpeeds.STOP;
        if (done()) return;
        if (!fault.isEmpty()) { abort(fault); return; }
        if (now < start || elapsed(now) >= BUDGET) { abort("Deadline"); return; }
        if (ticks == null || ticks.length != 3 || !Double.isFinite(imu)) {
            abort("Drive sensors");
            return;
        }
        if (last != 0) {
            double dt = (now - last) * 1e-9;
            double dh = Math.abs(normalizeRadians(imu - yaw));
            if (!(dt > 0 && dt <= .1) || dh > 5 * dt + .015) {
                abort("Loop gap or IMU jump");
                return;
            }
            if (dh > .002 || !Arrays.equals(prior, ticks)) stillSince = now;
            int pair = ticks[0] - ticks[2];
            if (Math.abs((long)(pair - (prior[0] - prior[2]))) > 1500 * dt + 4
                    || stage != P1 && stage != P2 && stage != PARK
                    && Math.abs((long)(pair - pairOrigin)) > 60) {
                abort("FL/RL disagreement");
                return;
            }
            for (int i = 0; i < 3; i++) {
                if (Math.abs((long)(ticks[i] - prior[i])) > 2800 * dt + 2) {
                    abort("Encoder jump " + i);
                    return;
                }
            }
        } else stillSince = now;
        route.sample(ticks, imu);
        if (!route.fault.isEmpty()) { abort(route.fault); return; }
        System.arraycopy(ticks, 0, prior, 0, 3);
        yaw = imu;
        boolean first = last == 0;
        last = now;
        if (first) {
            if (stage == AIM) { aim(now, ticks); return; }
            straight(P1);
        }
        if (stage == SETTLE) {
            if (now - stillSince >= 250_000_000L) planDeparture();
        } else if (stage == AIM) {
            score(now, ticks, raw, ready);
        } else if (motion == null) {
            if (now - stillSince >= 250_000_000L) arrived(now, ticks);
        } else {
            output = motion.step(now, ticks, route.heading, motion.ready ? sign : 0);
            if (motion.done) {
                if (!motion.settled) abort(motion.state);
                else arrived(now, ticks);
            }
        }
    }

    long scoringLeft(long now) {
        return Math.min(Mission.Stage.FIRST.limit - (now - aimStart) / 1_000_000L,
                BUDGET - elapsed(now) - (mode == Mode.AUTO ? c.parkMs : 0));
    }

    private void score(long now, int[] ticks, TargetObservation raw, boolean ready) {
        if (!at(1)) { abort("P1 displacement"); return; }
        if (!vision.done()) {
            output = vision.fineAlignment(now, ticks, route.heading, raw);
            if (vision.state == VisionCross.State.COMPLETE) settledHeading = route.heading;
            if (vision.state == VisionCross.State.ABORT && !vision.targetFailed) {
                abort(vision.reason);
                return;
            }
        } else vision.corrected = vision.project(raw);
        long left = scoringLeft(now);
        if (vision.targetFailed || left <= 100 || !feed && left <= c.pulseMs + 100) {
            output = WheelSpeeds.STOP;
            depart(vision.targetFailed ? vision.reason : "Scoring cutoff");
            return;
        }
        if (vision.state != VisionCross.State.COMPLETE) return;
        TargetObservation t = vision.corrected;
        boolean aligned = "RED SCORING".equals(t.identity)
                && Math.abs(t.bearingRadians) <= Math.toRadians(30)
                && Math.abs(t.bearingRadians - c.aimOffsetRad) <= AIM_TOLERANCE_RADIANS
                && t.isFresh(now, MAX_TARGET_AGE_NANOS);
        if (!aligned) { depart("Lock lost"); return; }
        if (Math.abs(normalizeRadians(route.heading - settledHeading)) > .005) {
            abort("Movement after vision verification");
            return;
        }
        boolean permit = lock.update(t, now, now - stillSince >= 250_000_000L) && ready;
        if (feed) {
            if (!permit) { depart("Pulse interrupted"); return; }
            if (now - pulseStart >= c.pulseMs * 1_000_000L) {
                feed = false;
                lock.reset();
                nextPulse = now + c.gapMs * 1_000_000L;
                if (++pulses == inventory) depart("Pulse budget exhausted");
            }
        } else if (permit && attempts < inventory && now >= nextPulse) {
            attempts++;
            pulseStart = now;
            feed = true;
        }
    }
}
