package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Owner.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.auto.Route.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.drive.*;

/** Computes one candidate output. Hardware commits only after mission and deadline checks. */
final class Navigation {
    final Calibration c;
    final EncoderPose odom;
    private final PedroBridge bridge;
    private final Follower follower;
    private final MecanumKinematics mixer = new MecanumKinematics();
    private final long[] moved = new long[4];
    private final long[] correctDirection = new long[4];
    private int[] previous;
    private boolean sampled;
    private Mission.Stage active = DONE;
    private long last, since = -1, timedStart = -1;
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
        if (c.encoder() && mode != Mission.Mode.PRELOAD) {
            odom =
                    new EncoderPose(
                            meters(origin),
                            c.forwardMetersPerTick,
                            c.lateralMetersPerTick,
                            c.maxTicksPerSecond);
            bridge = new PedroBridge(odom, c.forwardIps, c.lateralIps);
            follower = flower ? null : new Follower(c.follower(), bridge, bridge);
            if (follower != null) follower.setMaxPower(c.pathPower);
        } else {
            odom = null;
            bridge = null;
            follower = null;
        }
        entryHeading = origin.getHeading();
    }

    void sample(long ns, double yaw, int[] ticks) {
        if (!fault.isEmpty()) return;
        if (!Double.isFinite(yaw)) {
            fault = "IMU";
            return;
        }
        if (!sampled) {
            sampled = true;
            initialYaw = yaw;
            previousYaw = yaw;
        } else {
            double dt = (ns - last) * 1e-9;
            rate = normalizeRadians(yaw - previousYaw) / dt;
            if (dt <= 0 || dt > .5 || !Double.isFinite(rate) || Math.abs(rate * dt) > Math.PI / 2) {
                fault = "IMU/time discontinuity";
                return;
            }
        }
        heading = normalizeRadians(entryHeading + yaw - initialYaw);
        last = ns;
        previousYaw = yaw;
        if (odom == null) return;
        odom.sample(ns, ticks, yaw);
        if (!odom.valid) {
            fault = "Invalid encoder pose";
            return;
        }
        double[] demand = {output.frontLeft, output.frontRight, output.rearLeft, output.rearRight};
        for (int i = 0; i < 4; i++) {
            if (previous == null || ticks[i] != previous[i] || Math.abs(demand[i]) < .05)
                moved[i] = ns;
            if (previous == null
                    || Math.abs(demand[i]) < .05
                    || (ticks[i] - previous[i]) * demand[i] >= 0) correctDirection[i] = ns;
            if (ns - moved[i] > 400000000L) fault = "Encoder stopped " + i;
            else if (ns - correctDirection[i] > 400000000L) fault = "Encoder reversed " + i;
        }
        previous = ticks.clone();
        actual = bridge.getPose();
        heading = actual.getHeading();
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
        if (follower != null) follower.breakFollowing();
    }

    void enter(Mission.Stage s) {
        release();
        active = s;
        since = -1;
        progress = 0;
        timedStart = -1;
        if (follower != null) follower.updatePose();
        if (s.owner != PATH_FOLLOWER || !fault.isEmpty()) return;
        if (!sampled || odom != null && (actual == null || follower == null)) {
            fault = "No path localizer/follower";
            return;
        }
        int i = s.path;
        Pose from = startFor(i, c.directP6);
        if (odom != null) {
            if (!connected(c, actual, from)) {
                fault = "Unsafe connection to " + s;
                return;
            }
            Path leg = path(i, actual);
            // Core 2.1.2 also releases isBusy on wall-clock timeout. Leave only the
            // monotonic Mission timeout and require both parametric and physical arrival.
            leg.setTimeoutConstraint(Double.POSITIVE_INFINITY);
            leg.setTranslationalConstraint(c.positionTolerance);
            leg.setHeadingConstraint(c.headingTolerance);
            follower.followPath(leg, false);
        } else if (Math.abs(normalizeRadians(heading - from.getHeading())) > c.headingTolerance) {
            fault = "Timed start heading " + s;
        }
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
            if (!stationary) output = mixer.toWheelSpeeds(new DriveIntent(0, 0, turn));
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
            if (!facing) output = mixer.toWheelSpeeds(new DriveIntent(0, 0, correction(error)));
            return settle(age, facing && still());
        }
        if (odom == null) {
            Calibration.Leg leg = c.timed.get(s);
            if (timedStart < 0) timedStart = age;
            boolean done = age - timedStart >= leg.ms;
            output =
                    mixer.toWheelSpeeds(
                            new DriveIntent(
                                    done ? 0 : leg.right,
                                    done ? 0 : leg.forward,
                                    path && !facing ? correction(error) : 0));
            return settle(age, done && facing && still());
        }
        if (path) {
            if (follower.isBusy()) {
                follower.update();
                progress = follower.getPathCompletion();
                output = bridge.output;
            }
            if (follower.isBusy()) return false;
            output = WheelSpeeds.STOP;
            if (!follower.atParametricEnd()
                    || !Double.isFinite(progress)
                    || actual.distanceFrom(RED[s.path]) > c.positionTolerance
                    || !facing) {
                fault = "Incomplete Pedro path " + s;
                return false;
            }
            return settle(age, still());
        }
        // Heading pi: positive strafe is +field Y. No turn command with deployed linkage.
        double dx = RED[3].getX() - actual.getX();
        double dy = RED[3].getY() - actual.getY();
        double right = 0, forward = 0;
        boolean inside;
        if (s == APPROACH || s == RETREAT) {
            if (Math.abs(dy)
                    > c.positionTolerance + (s == RETREAT && c.cycles > 0 ? c.amplitudeIn : 0)) {
                fault = "Flower lateral clearance";
                return false;
            }
            if (s == RETREAT && actual.getX() > RED[2].getX() + c.positionTolerance) {
                fault = "Retreat overshoot";
                return false;
            }
            if (s == APPROACH && dx > c.positionTolerance) {
                fault = "Approach overshoot";
                return false;
            }
            inside = s == APPROACH ? Math.abs(dx) <= c.positionTolerance : clearToRetract();
            if (!inside) forward = s == APPROACH ? c.approach : -c.approach;
        } else {
            if (Math.abs(dx) > c.positionTolerance
                    || Math.abs(dy) > c.amplitudeIn + c.positionTolerance) {
                fault = "Oscillation envelope";
                return false;
            }
            double e = dy + (s == LEFT ? -c.amplitudeIn : s == RIGHT ? c.amplitudeIn : 0);
            inside = Math.abs(e) <= c.positionTolerance;
            if (!inside) right = Math.copySign(c.strafe, e);
        }
        output = mixer.toWheelSpeeds(new DriveIntent(right, forward, 0));
        return settle(age, inside && still());
    }
}
