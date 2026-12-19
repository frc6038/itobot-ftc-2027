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

    // Include the final chassis pose. A locally cheaper reverse departure costs more at Point2.
    static double rotation(double heading, boolean reverse2, boolean reverse3) {
        double a = POINTS[2].getHeading() + (reverse2 ? Math.PI : 0);
        double b = POINTS[3].getHeading() + (reverse3 ? Math.PI : 0);
        return Math.abs(normalizeRadians(a - heading)) + Math.abs(normalizeRadians(b - a))
                + (reverse3 ? Math.PI : 0);
    }

    // One complete operator run. Timing is per command, never a ball sensor.
    static final class Approval {
        final long[] durations = new long[Mission.MAX_POLLEN];
        final long[] gaps = new long[Mission.MAX_POLLEN];
        double minRange = Double.POSITIVE_INFINITY, maxRange;
        long parkMs;
        int count;
        boolean accepted;
        double offset = AIM_BEARING_OFFSET_RADIANS;

        boolean valid() {
            if (count < 1 || count > Mission.MAX_POLLEN || parkMs <= 0 || parkMs >= BUDGET
                    || !(minRange >= VisionCross.MIN_CAPTURE && minRange <= maxRange
                    && maxRange <= VisionCross.MAX_CAPTURE)) return false;
            long total = 0;
            for (int i = 0; i < count; i++) {
                if (durations[i] <= 0 || durations[i] >= Mission.Stage.FIRST.limit
                        || (i == 0 ? gaps[i] != 0 : gaps[i] <= 0)
                        || gaps[i] >= Mission.Stage.FIRST.limit) return false;
                total += durations[i] + gaps[i];
            }
            return total < Mission.Stage.FIRST.limit && total + parkMs < BUDGET;
        }

        static Approval configured(Calibration c) {
            Approval a = new Approval();
            if (!c.permitted(Mission.Mode.PRELOAD)) return a;
            a.count = PRELOAD;
            a.minRange = c.minRangeMeters;
            a.maxRange = c.maxRangeMeters;
            a.offset = c.aimOffsetRad;
            a.parkMs = c.parkingVerified ? c.parkMs : PARK_RESERVE_MS;
            Arrays.fill(a.durations, c.pulseMs);
            Arrays.fill(a.gaps, 1, PRELOAD, c.gapMs);
            a.accepted = true;
            return a;
        }

        boolean usable() {
            return accepted && count == PRELOAD && valid();
        }

        static Approval read(String record, double scale) {
            Approval a = new Approval();
            String[] v = record.split(" ");
            try {
                if (v.length < 7 || Double.parseDouble(v[0]) != scale) return a;
                a.count = Integer.parseInt(v[1]);
                if (a.count < 1 || a.count > Mission.MAX_POLLEN || v.length != 5 + 2 * a.count)
                    return new Approval();
                a.minRange = Double.parseDouble(v[2]);
                a.maxRange = Double.parseDouble(v[3]);
                a.parkMs = Long.parseLong(v[4]);
                for (int i = 0; i < a.count; i++) {
                    a.durations[i] = Long.parseLong(v[5 + 2 * i]);
                    a.gaps[i] = Long.parseLong(v[6 + 2 * i]);
                }
                if (a.valid()) return a;
            } catch (NumberFormatException ignored) {
                // Reject incomplete records. Loading data alone never grants approval.
            }
            return new Approval();
        }
    }

    final DryRoute route;
    final Approval profile;
    final boolean scoringEnabled;
    final VisionCross vision = new VisionCross(0, VisionCross.Frame.CAMERA,
            VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
    private final ShotLock lock;
    private final double offset;
    private final long start;
    private final int[] prior = new int[3];
    long departureMs = -1;
    private long last, stillSince, aimStart, pulseStart, nextPulse;
    private double yaw, goal, settledHeading;
    private MotionPrimitive motion;
    private int sign;
    // e39b535 took 3318 ms for P1 after arming. Budget two similar stops,
    // extra straight travel and two pivots when no measured reserve exists.
    static final long PARK_RESERVE_MS = 15000;
    Stage stage;
    WheelSpeeds output = WheelSpeeds.STOP;
    boolean feed;
    int attempts, pulses;
    String reason = "", scoring = "NONE";

    SafeMission(Approval approval, double scale, long start) {
        vision.allowScrub = true;
        this.start = start;
        profile = approval;
        scoringEnabled = profile.usable();
        offset = scoringEnabled ? profile.offset : AIM_BEARING_OFFSET_RADIANS;
        lock = new ShotLock("RED", offset, VisionCross.MIN_CAPTURE, VisionCross.MAX_CAPTURE);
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
        if (Math.abs(d) > TOL) {
            MotionPrimitive.Turn turn = new MotionPrimitive.Turn(Math.abs(d));
            turn.allowScrub = true;
            motion = turn;
        }
    }

    private void aim(long now, int[] ticks) {
        stage = AIM;
        aimStart = now;
        route.monitorPivot(true);
        vision.beginAlignment(now, ticks, route.heading, offset);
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
        if (Math.abs(normalizeRadians(route.heading - REAR)) > Math.toRadians(38)) {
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
        } else if (Math.abs(normalizeRadians(goal - route.heading)) > TOL) {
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
                route.advance();
                pivot(CORNER, POINTS[3].getHeading());
                break;
            case CORNER: straight(PARK); break;
            case PARK: stage = COMPLETE; break;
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
            // On lines the left encoders should agree. During
            // commanded scrub Turn checks each wheel against its own direction.
            boolean straight = stage == P1 || stage == P2 || stage == PARK;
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
        route.sample(ticks, imu);
        if (!route.fault.isEmpty()) { abort(route.fault); return; }
        System.arraycopy(ticks, 0, prior, 0, 3);
        yaw = imu;
        boolean first = last == 0;
        last = now;
        if (first) straight(P1);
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

    boolean prepareShooter(long now) {
        // Never spin an unneeded shaft during navigation. Start only after the
        // rear pivot settles and RED SCORING has been acquired.
        return scoringEnabled && stage == AIM && vision.corrected.visible
                && "RED SCORING".equals(vision.corrected.identity) && !vision.targetFailed
                && scoringLeft(now) > 100;
    }

    long parkReserve() {
        return scoringEnabled ? profile.parkMs : PARK_RESERVE_MS;
    }

    long scoringLeft(long now) {
        return Math.min(Mission.Stage.FIRST.limit - (now - aimStart) / 1_000_000L,
                BUDGET - elapsed(now) - parkReserve());
    }

    private void score(long now, int[] ticks, TargetObservation raw, boolean ready) {
        if (!vision.done()) {
            output = vision.fineAlignment(now, ticks, route.heading, raw);
            if (vision.state == VisionCross.State.COMPLETE) settledHeading = route.heading;
            if (vision.state == VisionCross.State.ABORT && !vision.targetFailed) {
                abort(vision.reason);
                return;
            }
        } else vision.corrected = vision.project(raw);
        long left = scoringLeft(now);
        if (vision.targetFailed || left <= 100 || scoringEnabled && !feed && left <= profile.durations[pulses] + 100) {
            output = WheelSpeeds.STOP;
            depart(vision.targetFailed ? vision.reason : "Scoring cutoff");
            return;
        }
        if (vision.state != VisionCross.State.COMPLETE) return;
        if (!scoringEnabled) {
            depart("No verified four-ball range and feed timing");
            return;
        }
        TargetObservation t = vision.corrected;
        boolean aligned = "RED SCORING".equals(t.identity)
                && Math.abs(t.bearingRadians) <= Math.toRadians(30)
                && Math.abs(t.bearingRadians - offset) <= AIM_TOLERANCE_RADIANS
                && t.isFresh(now, MAX_TARGET_AGE_NANOS);
        if (!aligned) { depart("Lock lost"); return; }
        if (Math.abs(normalizeRadians(route.heading - settledHeading)) > .005) {
            abort("Movement after vision verification");
            return;
        }
        boolean inRange = t.rangeMeters >= profile.minRange && t.rangeMeters <= profile.maxRange;
        boolean permit = lock.update(t, now, inRange && now - stillSince >= 250_000_000L) && ready;
        if (feed) {
            if (!permit) { depart("Pulse interrupted"); return; }
            if (now - pulseStart >= profile.durations[pulses] * 1_000_000L) {
                feed = false;
                lock.reset();
                if (++pulses == PRELOAD) depart("Pulse budget exhausted");
                else nextPulse = now + profile.gaps[pulses] * 1_000_000L;
            }
        } else if (permit && attempts < PRELOAD && now >= nextPulse) {
            attempts++;
            pulseStart = now;
            feed = true;
        }
    }
}
