package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Owner.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.auto.Route.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.drive.*;

/** Computes one candidate output. Hardware commits only after mission and deadline checks. */
final class Navigation {
    final Calibration c;
    final EncoderPose odom;
    private PathTracker tracker;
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
    }

    void enter(Mission.Stage s) {
        release();
        active = s;
        since = -1;
        progress = 0;
        if (s == LEFT || s == RIGHT || s == CENTER) {
            fault = "FLOWER lateral sweep prohibited";
            return;
        }
        if (s.owner != PATH_FOLLOWER || !fault.isEmpty()) return;
        if (!sampled
                || actual == null
                || !c.pathReady()
                || !connected(c, actual, startFor(s.path, c.directP6))) {
            fault = "Unsafe connection to " + s;
            return;
        }
        tracker =
                new PathTracker(
                        c,
                        path(s.path, actual),
                        false,
                        RED[s.path].getHeading(),
                        odom.getPose(),
                        last);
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

    private boolean clearToRetract() {
        return actual.getX() >= RED[3].getX() + c.clearanceIn
                && Math.abs(RED[2].getX() - actual.getX()) <= c.positionTolerance
                && Math.abs(RED[3].getY() - actual.getY())
                        <= c.positionTolerance + (c.cycles > 0 ? c.amplitudeIn : 0);
    }

    boolean compute(Mission.Stage s, long age, double turn, boolean stationary) {
        output = WheelSpeeds.STOP;
        if (!fault.isEmpty()) return false;
        if (active != s || !sampled || age < 0) {
            fault = "Invalid drive owner or time";
            return false;
        }
        if (s.owner == VISION_ALIGNMENT) {
            if (!stationary) output = AutoDrive.mix(0, turn);
            return false;
        }
        if (s.owner == IDLE) {
            if (s == DEPLOY || s == RETRACT) {
                if (!still()
                        || Math.abs(normalizeRadians(Math.PI - heading)) > c.headingTolerance
                        || actual != null
                                && (s == DEPLOY
                                        ? actual.distanceFrom(RED[2]) > c.positionTolerance
                                        : !clearToRetract())) fault = "Movement during lift";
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
