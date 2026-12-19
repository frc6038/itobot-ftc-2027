package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Owner.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.auto.Route.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.vision.*;

/** Computes one candidate output. Hardware commits only after mission and deadline checks. */
final class Navigation {
    final Calibration c;
    final EncoderPose odom;
    private PathTracker tracker;
    private final boolean full;
    private int[] counts;
    private MotionPrimitive.Turn pivot;
    private int pivotSign;
    private double pivotHeading;
    private Pose pivotOrigin, pivotCenter;
    private VisionCross alignment;
    private boolean rearDeparture;
    TargetObservation corrected = TargetObservation.NONE;
    private boolean sampled;
    private Mission.Stage active = DONE;
    private long last, since = -1;
    private double initialYaw, previousYaw, rate, entryHeading;
    double heading, progress;
    Pose actual;
    String fault = "";
    WheelSpeeds output = WheelSpeeds.STOP;

    Navigation(Calibration c, Mission.Mode mode) {
        this.c = c;
        full = mode == Mission.Mode.COMPETITION || mode == Mission.Mode.REHEARSAL;
        boolean flower = mode == Mission.Mode.FLOWER;
        Pose origin =
                flower
                        ? RED[2]
                        : mode == Mission.Mode.PATH
                                ? startFor(c.testPath.path, c.directP6)
                                : RED[0];
        odom = mode == Mission.Mode.PRELOAD ? null : new EncoderPose(meters(origin), c);
        entryHeading = origin.getHeading();
    }

    void sample(long ns, double yaw, int[] ticks) {
        if (!fault.isEmpty()) return;
        if (odom != null) {
            odom.sample(ns, ticks, yaw, output);
            if (!odom.valid) {
                fault = odom.fault;
                release();
                return;
            }
            actual = inches(odom.getPose());
            heading = actual.getHeading();
            rate = odom.omega;
        } else {
            if (!Double.isFinite(yaw)) {
                fault = "IMU";
                release();
                return;
            }
            if (!sampled) initialYaw = yaw;
            else {
                double dt = (ns - last) * 1e-9, dh = normalizeRadians(yaw - previousYaw);
                if (!(dt > 0 && dt <= .5) || Math.abs(dh) > Math.PI / 2) {
                    fault = "IMU/time discontinuity";
                    release();
                    return;
                }
                rate = dh / dt;
            }
            heading = normalizeRadians(entryHeading + yaw - initialYaw);
            previousYaw = yaw;
        }
        counts = ticks;
        sampled = true;
        last = ns;
    }

    boolean still() {
        return Math.abs(rate) < Math.toRadians(5)
                && (odom == null || Math.hypot(odom.vx, odom.vy) < .025);
    }

    static boolean connected(Calibration c, Pose actual, Pose expected) {
        return actual.distanceFrom(expected) <= c.connectionIn
                && Math.abs(normalizeRadians(actual.getHeading() - expected.getHeading()))
                        <= c.connectionRad;
    }

    void release() {
        active = DONE;
        output = WheelSpeeds.STOP;
        tracker = null;
        pivot = null;
        alignment = null;
    }

    void enter(Mission.Stage s) {
        release();
        active = s;
        since = -1;
        progress = 0;
        if (!fault.isEmpty()) return;
        if (s == DEPLOY || s == RETRACT) {
            // Validate before AutoBase commits the servo command, and again during travel.
            if (!safeForLift(s)) fault = "Unsafe lift transition";
            return;
        }
        if (s == ORIENT_FIRST || s == ORIENT_SECOND) {
            int i = s == ORIENT_FIRST ? 1 : 6;
            if (!full || !c.routeAccepted() || actual == null || !connected(c, actual, RED[i])) {
                fault = "Unverified scoring pivot";
                return;
            }
            startPivot(shootingHeading(i), RED[i]);
            return;
        }
        if (full && s.owner == VISION_ALIGNMENT) {
            int i = s == FIRST ? 1 : 6;
            if (!rearDeparture || actual == null || actual.distanceFrom(RED[i]) > c.connectionIn
                    || Math.abs(normalizeRadians(shootingHeading(i) - heading)) > Math.toRadians(3)) {
                fault = "Rear shooting pose not reached";
                return;
            }
            alignment = new VisionCross(0, VisionCross.Frame.CAMERA, VisionMount.UNKNOWN, VisionMount.UNKNOWN, 0);
            alignment.beginAlignment(last, counts, heading, c.aimOffsetRad);
            return;
        }
        if (s.owner != PATH_FOLLOWER) return;
        if (!sampled || actual == null || !c.pathReady() || full && !c.routeAccepted()) {
            fault = "Unverified path or localization";
            return;
        }
        Pose expected = startFor(s.path, c.directP6);
        if (full && rearDeparture && (s == P2 || s == PARK)) {
            if (actual.distanceFrom(expected) > c.connectionIn
                    || Math.abs(normalizeRadians(heading - shootingHeading(s == P2 ? 1 : 6)))
                            > Math.toRadians(38)) {
                fault = "Unsafe rear departure";
                return;
            }
            // Only departure from rear scoring changes the existing path-entry convention.
            rearDeparture = false;
            Pose tangent = s == P2 ? C2 : RED[7];
            startPivot(Math.atan2(tangent.getY() - actual.getY(), tangent.getX() - actual.getX()), expected);
            if (pivot != null) return;
        } else if (!connected(c, actual, expected)) {
            fault = "Unsafe connection to " + s;
            return;
        }
        follow(s);
    }

    private void startPivot(double goal, Pose center) {
        pivotCenter = center;
        double delta = normalizeRadians(goal - heading);
        if (Math.abs(delta) <= Math.toRadians(3)) return;
        pivotHeading = goal;
        pivotOrigin = actual;
        pivotSign = delta > 0 ? 1 : -1;
        pivot = new MotionPrimitive.Turn(Math.abs(delta));
        pivot.step(last, counts, heading, 0);
    }

    private void follow(Mission.Stage s) {
        tracker =
                new PathTracker(
                        c,
                        path(s.path, actual),
                        false,
                        RED[s.path].getHeading(),
                        odom.getPose(),
                        last);
    }

    boolean aim(TargetObservation raw, ShotLock lock, long now) {
        output = WheelSpeeds.STOP;
        if (!fault.isEmpty()) return false;
        if (alignment == null || active.owner != VISION_ALIGNMENT) {
            fault = "Missing vision owner";
            return false;
        }
        if (actual.distanceFrom(RED[active == FIRST ? 1 : 6]) > c.connectionIn) {
            fault = "Scoring displacement";
            return false;
        }
        if (!alignment.done()) {
            output = alignment.fineAlignment(last, counts, heading, raw);
            corrected = alignment.corrected;
            if (alignment.state == VisionCross.State.ABORT) fault = alignment.reason;
            if (alignment.state != VisionCross.State.COMPLETE) return false;
        } else corrected = alignment.project(raw);
        if (!"RED SCORING".equals(corrected.identity) || !corrected.isFresh(now, RobotConfig.Vision.MAX_TARGET_AGE_NANOS)
                || Math.abs(corrected.bearingRadians) > Math.toRadians(30)
                || Math.abs(corrected.bearingRadians - c.aimOffsetRad) > RobotConfig.Vision.AIM_TOLERANCE_RADIANS
                || !still()) {
            fault = "Lost settled scoring lock";
            return false;
        }
        return lock.update(corrected, now, true);
    }

    String controller() {
        if (pivot != null) return "IMU pivot " + pivot.state;
        if (alignment != null) return "AprilTag " + alignment.state;
        return active.owner.name();
    }

    private double correction(double error) {
        return -Math.copySign(
                Math.min(
                        RobotConfig.Heading.MAX_CORRECTION,
                        Math.abs(error) * RobotConfig.Heading.KP),
                error);
    }

    private boolean settle(long ms, boolean inside) {
        if (!inside) since = -1;
        else if (since < 0) since = ms;
        return since >= 0 && ms - since >= 150;
    }

    private boolean safeForLift(Mission.Stage s) {
        return actual != null && still()
                && Math.abs(normalizeRadians(Math.PI - heading)) <= c.headingTolerance
                && (s == DEPLOY ? actual.distanceFrom(RED[2]) <= c.positionTolerance : clearToRetract());
    }

    private boolean clearToRetract() {
        return actual.getX() >= RED[3].getX() + c.clearanceIn
                && Math.abs(RED[2].getX() - actual.getX()) <= c.positionTolerance
                && Math.abs(RED[3].getY() - actual.getY())
                        <= c.positionTolerance;
    }

    boolean compute(Mission.Stage s, long age, double turn, boolean stationary) {
        output = WheelSpeeds.STOP;
        if (!fault.isEmpty()) return false;
        if (active != s || !sampled || age < 0) {
            fault = "Invalid drive owner or time";
            return false;
        }
        if (pivot != null) {
            if (actual.distanceFrom(pivotOrigin) > Math.min(c.connectionIn, 40 * c.forwardMetersPerTick / IN)
                    || actual.distanceFrom(pivotCenter) > c.connectionIn) {
                fault = "Pivot drift: inspect FL/RL";
                return false;
            }
            output = pivot.step(last, counts, heading, pivot.ready ? pivotSign : 0);
            if (!pivot.done) return false;
            if (!pivot.settled || Math.abs(normalizeRadians(pivotHeading - heading)) > Math.toRadians(3)) {
                fault = "Pivot: " + pivot.state;
                return false;
            }
            pivot = null;
            if (s.owner == PATH_FOLLOWER) {
                follow(s);
                return false;
            }
            rearDeparture = true;
            return true;
        }
        if (s.owner == VISION_ALIGNMENT) {
            if (full) fault = "Use guarded scoring alignment";
            else if (!stationary) output = AutoDrive.mix(0, turn);
            return false;
        }
        if (s.owner == IDLE) {
            if (s == DEPLOY || s == RETRACT) {
                if (!safeForLift(s)) fault = "Movement during lift";
            }
            return false;
        }
        if (s == FACE && actual != null && actual.distanceFrom(RED[2]) > c.positionTolerance) {
            fault = "Moved outside deployment zone";
            return false;
        }
        boolean path = s.owner == PATH_FOLLOWER;
        double goal = path ? RED[s.path].getHeading() : Math.PI;
        double error = normalizeRadians(goal - heading);
        boolean facing = Math.abs(error) <= c.headingTolerance;
        if (!path && s != FACE && !facing) {
            fault = "Lift heading lost";
            return false;
        }
        if (s == FACE) {
            if (!facing) output = AutoDrive.mix(0, correction(error));
            return settle(age, facing && still());
        }
        if (path) {
            tracker.update(last, odom);
            if (!tracker.fault.isEmpty()) {
                fault = tracker.fault;
                release();
                return false;
            }
            output = tracker.output;
            progress = tracker.progress;
            return tracker.done;
        }
        if (actual == null || (s != APPROACH && s != RETREAT)) {
            fault = "Unsupported local movement";
            return false;
        }
        double dx = RED[3].getX() - actual.getX();
        double dy = RED[3].getY() - actual.getY();
        if (Math.abs(dy) > c.positionTolerance
                || (s == RETREAT && actual.getX() > RED[2].getX() + c.positionTolerance)
                || (s == APPROACH && dx > c.positionTolerance)) {
            fault = "Flower clearance";
            return false;
        }
        boolean inside = s == APPROACH ? Math.abs(dx) <= c.positionTolerance : clearToRetract();
        if (!inside) output = AutoDrive.mix(s == APPROACH ? c.approach : -c.approach, 0);
        return settle(age, inside && still());
    }
}
