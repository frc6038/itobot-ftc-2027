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

/** Relative straight travel and continuous IMU heading. Only the OpMode commits outputs. */
final class SafeMission {
    static final int PRELOAD = Mission.MAX_POLLEN;
    enum Stage { P1, REAR_TURN, AIM, SETTLE, DEPART, P2, CORNER, PARK, COMPLETE, ABORT }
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

    // PARK is position-scored. The final chassis may point along or opposite the line.
    static double rotation(double heading, boolean reverse2, boolean reverse3) {
        double a = POINTS[2].getHeading() + (reverse2 ? Math.PI : 0);
        double b = POINTS[3].getHeading() + (reverse3 ? Math.PI : 0);
        return Math.abs(normalizeRadians(a - heading)) + Math.abs(normalizeRadians(b - a));
    }

    // Provisional TimedAuto windows from main. No per-ball timing is measured.
    static final long SPINUP_MS = 3000, SHOOT_MS = 5000;
    // Provisional RT cap near a 544 ms permitted TeleOp command in the Hub
    // log. This is not a measured ball transit time.
    static final long FEED_MS = 550;
    private static final double PARK_TOL = Math.toRadians(4);
    final DryRoute route;
    final VisionCross vision = new VisionCross(0, VisionCross.Frame.CAMERA,
            VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
    private final ShotLock lock;
    private final MotionPrimitive.PivotRest pivotRest = new MotionPrimitive.PivotRest();
    private final long start;
    private final int[] prior = new int[3], reverseTicks = new int[3];
    long departureMs = -1;
    private long last, stillSince, pulseEnd;
    private long spinStart = -1, feedStart = -1, alignedAt = -1;
    private double yaw, goal, settledHeading;
    MotionPrimitive motion;
    private int sign;
    Stage stage;
    WheelSpeeds output = WheelSpeeds.STOP;
    boolean feed;
    int attempts, pulses;
    String reason = "", scoring = "NONE";

    SafeMission(double scale, long start) {
        vision.allowScrub = true;
        this.start = start;
        lock = new ShotLock("RED", AIM_BEARING_OFFSET_RADIANS, VisionCross.MIN_CAPTURE, VisionCross.MAX_CAPTURE);
        route = new DryRoute(scale);
        stage = P1;
        if (!route.fault.isEmpty()) abort(route.fault);
    }

    String straightStatus() {
        if (!(motion instanceof MotionPrimitive.Straight)) return "";
        return " phase=" + motion.state + " tps=" + motion.speed
                + " signedRemainingTicks=" + route.signedLineTicks();
    }

    boolean done() { return stage == ABORT || stage == COMPLETE; }

    void abort(String why) {
        if (attempts > 0 && pulses < PRELOAD) scoring = "PARTIAL";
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
        if (!route.fault.isEmpty()) { abort(route.fault); return; }
        sign = 1;
        motion = new MotionPrimitive.Straight(route);
    }

    private void pivot(Stage next, double target) {
        stage = next;
        goal = target;
        route.monitorPivot(true);
        double d = normalizeRadians(target - route.heading);
        sign = d > 0 ? 1 : -1;
        motion = null;
        if (Math.abs(d) > pivotTolerance()) {
            MotionPrimitive.Turn turn = new MotionPrimitive.Turn(Math.abs(d));
            turn.allowScrub = true;
            motion = turn;
        }
    }

    private void aim(long now, int[] ticks) {
        stage = AIM;
        route.monitorPivot(true);
        vision.beginAlignment(now, ticks, route.heading, AIM_BEARING_OFFSET_RADIANS);
    }

    void skipScoring(String why) {
        if (stage != AIM) { abort(why); return; }
        output = WheelSpeeds.STOP;
        depart(why);
    }

    private void depart(String why) {
        feed = false;
        scoring = pulses == PRELOAD && pulses > 0 ? "PULSES_COMPLETE"
                : attempts > 0 ? "PARTIAL" : "NONE";
        reason = why;
        departureMs = elapsed(last);
        stage = SETTLE;
        // A target can disappear in a live turn. Recalculate from the settled heading.
        if (last - stillSince >= 250_000_000L) planDeparture();
    }

    private void planDeparture() {
        // pivot() takes the shortest turn from the current settled IMU heading.
        pivot(DEPART, route.advance());
    }

    private double pivotTolerance() {
        return stage == DEPART || stage == CORNER ? PARK_TOL : TOL;
    }

    private void arrived(long now, int[] ticks) {
        if (motion instanceof MotionPrimitive.Straight) {
            if (!at(route.path) || route.remainingTicks() > 40) {
                abort("Endpoint displacement");
                return;
            }
        } else if (Math.abs(normalizeRadians(goal - route.heading)) > pivotTolerance()) {
            abort("Pivot pose");
            return;
        }
        switch (stage) {
            case P1: pivot(REAR_TURN, REAR); break;
            case REAR_TURN:
                aim(now, ticks);
                break;
            case DEPART: straight(P2); break;
            case P2:
                pivot(CORNER, route.advance());
                break;
            case CORNER: straight(PARK); break;
            case PARK: stage = COMPLETE; break;
            default: abort("Invalid transition");
        }
    }

    void step(long now, int[] ticks, double imu, TargetObservation raw, boolean ready, String scoringFault) {
        WheelSpeeds previousOutput = output;
        output = WheelSpeeds.STOP;
        if (done()) return;
        if (now < start || elapsed(now) >= BUDGET) { abort("Deadline"); return; }
        if (ticks == null || ticks.length != 3 || !Double.isFinite(imu)) {
            abort("Drive sensors");
            return;
        }
        if (last != 0) {
            double dt = (now - last) * 1e-9;
            double dh = normalizeRadians(imu - yaw);
            if (!(dt > 0 && dt <= .1) || Math.abs(dh) > 5 * dt + .015) {
                abort("Loop gap or IMU jump");
                return;
            }
            int pair = ticks[0] - ticks[2];
            // On lines the left encoders should agree. During
            // commanded scrub Turn checks each wheel against its own direction.
            boolean straight = stage == P1 || stage == P2 || stage == PARK;
            if (straight ? Math.abs(dh) > .002 || !Arrays.equals(prior, ticks)
                    : pivotRest.moved(ticks, imu, dh, dt, previousOutput)) stillSince = now;
            if (straight && Math.abs((long)(pair - (prior[0] - prior[2]))) > 1500 * dt + 4) {
                abort("FL/RL disagreement");
                return;
            }
            for (int i = 0; i < 3; i++) {
                long delta = Math.abs((long)(ticks[i] - prior[i]));
                if (motion instanceof MotionPrimitive.Turn && motion.sign == 0 && delta > 40) {
                    abort("Uncommanded wheel motion " + i);
                    return;
                }
                if (delta > 2800 * dt + 2) {
                    abort("Encoder jump " + i);
                    return;
                }
            }
        } else stillSince = now;
        route.sample(ticks, imu, MotionPrimitive.PivotRest.powered(previousOutput));
        if (!route.fault.isEmpty()) { abort(route.fault); return; }
        System.arraycopy(ticks, 0, prior, 0, 3);
        yaw = imu;
        boolean first = last == 0;
        last = now;
        if (first) straight(P1);
        if (stage == SETTLE) {
            if (now - stillSince >= 250_000_000L) planDeparture();
        } else if (stage == AIM) {
            if (!scoringFault.isEmpty()) skipScoring(scoringFault);
            else score(now, ticks, raw, ready);
        } else if (motion == null) {
            if (now - stillSince >= 250_000_000L) arrived(now, ticks);
        } else {
            // Present positive travel to the unchanged straight controller,
            // including precision recovery. Reverse translation, never yaw.
            boolean reverse = motion instanceof MotionPrimitive.Straight && route.direction < 0;
            if (reverse) for (int i = 0; i < 3; i++) reverseTicks[i] = -ticks[i];
            output = motion.step(now, reverse ? reverseTicks : ticks, route.heading, motion.ready ? sign : 0);
            if (reverse && output != WheelSpeeds.STOP)
                output = new WheelSpeeds(-output.frontRight, -output.frontLeft, -output.rearRight, -output.rearLeft);
            if (motion.done) {
                // 1797710441905 settled at 157.843° for a 154.755° departure.
                // Only a completed, stopped trim may use the parking tolerance.
                boolean parkingResidual = (stage == DEPART || stage == CORNER)
                        && motion instanceof MotionPrimitive.Turn && motion.braking
                        && "Outside provisional tolerance".equals(motion.state)
                        && Math.abs(normalizeRadians(goal - route.heading)) <= PARK_TOL;
                if (motion.settled || parkingResidual) arrived(now, ticks);
                else abort(motion.state);
            }
        }
    }

    boolean prepareShooter(long now) {
        // Start at the stationary P1 boundary, before the IMU pivot ramp.
        return (stage == REAR_TURN || stage == AIM) && elapsed(now) < BUDGET;
    }

    void shooterStarted(long now) { spinStart = now; }

    boolean spinTimedOut(long now) {
        return spinStart >= 0 && now - spinStart >= SPINUP_MS * 1_000_000L;
    }

    long scoringLeft(long now) {
        long left = BUDGET - elapsed(now);
        return feedStart < 0 ? left : Math.min(left, SHOOT_MS - (now - feedStart) / 1_000_000L);
    }

    private void score(long now, int[] ticks, TargetObservation raw, boolean ready) {
        if (!vision.done()) {
            output = vision.fineAlignment(now, ticks, route.heading, raw);
            if (vision.state == VisionCross.State.COMPLETE) {
                settledHeading = route.heading;
                alignedAt = now;
            }
            if (vision.state == VisionCross.State.ABORT && !vision.targetFailed) {
                abort(vision.reason);
                return;
            }
        } else vision.corrected = vision.project(raw);
        if (vision.targetFailed || scoringLeft(now) <= 100) {
            skipScoring(vision.targetFailed ? vision.reason : "Scoring cutoff");
            return;
        }
        if (vision.state != VisionCross.State.COMPLETE) return;
        TargetObservation t = vision.corrected;
        boolean aligned = "RED SCORING".equals(t.identity)
                && Math.abs(t.bearingRadians) <= Math.toRadians(30)
                && Math.abs(t.bearingRadians - AIM_BEARING_OFFSET_RADIANS) <= AIM_TOLERANCE_RADIANS
                && t.isFresh(now, MAX_TARGET_AGE_NANOS);
        if (!aligned) { depart("Lock lost"); return; }
        if (Math.abs(normalizeRadians(route.heading - settledHeading)) > .005) {
            skipScoring("Movement after vision verification");
            return;
        }
        boolean locked = lock.update(t, now, now - stillSince >= 250_000_000L);
        if (feedStart < 0 && now - alignedAt >= SPINUP_MS * 1_000_000L) {
            depart("Scoring lock timeout");
            return;
        }
        if (spinStart < 0 || now < spinStart) return;
        if (!ready && feedStart < 0 && spinTimedOut(now)) {
            depart("Shaft not ready");
            return;
        }
        if (feed) {
            // Split the bounded RT window across at most four starts. A speed
            // dip cuts both outputs immediately and consumes this attempt.
            boolean complete = now >= pulseEnd;
            if (!locked || !ready || complete) {
                feed = false;
                lock.reset();
                if (complete && locked && ready) pulses++;
                if (!locked || attempts == PRELOAD) depart(!locked ? "Lock lost" : "Feed budget exhausted");
            }
        } else if (locked && ready && attempts < PRELOAD) {
            if (feedStart < 0) feedStart = now;
            long duration = Math.min(FEED_MS, scoringLeft(now) - 100);
            attempts++;
            pulseEnd = now + duration * 1_000_000L;
            feed = true;
        }
    }
}
