package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.Pose2d;

/** Pure pursuit with differential wheel limits. Positive omega is CCW, mixer turn is CW. */
final class PathTracker {
    private final Calibration c;
    private final PedroBridge curve;
    private final boolean reverse;
    private final double finalHeading;
    private final Pose2d pivot;
    private long last, settled = -1;
    private double left, right;
    double progress, headingError, targetX, targetY, crossTrack;
    String fault = "";
    boolean done;
    WheelSpeeds output = WheelSpeeds.STOP;

    PathTracker(Calibration c, Path path, boolean reverse, double heading, Pose2d start, long ns) {
        this.c = c;
        this.reverse = reverse;
        finalHeading = heading;
        pivot = start;
        last = ns;
        curve = path == null ? null : new PedroBridge(path);
        if (!c.pathReady() || !Double.isFinite(heading)) abort("Calibration/heading invalid");
    }

    void abort(String why) {
        fault = why;
        output = WheelSpeeds.STOP;
        left = right = 0;
    }

    static double bearingError(double dx, double dy, double heading, boolean reverse) {
        return normalizeRadians(Math.atan2(dy, dx) - heading - (reverse ? Math.PI : 0));
    }

    static double curvature(double lateral, double distanceSquared) {
        return distanceSquared < 1e-12 ? 0 : 2 * lateral / distanceSquared;
    }

    double speedLimit(double k, double remaining) {
        double speed = reverse ? c.reverseMps : c.forwardMps;
        return Math.min(
                Math.min(
                        speed / (1 + Math.abs(k) * c.trackMeters / 2),
                        k == 0 ? speed : c.turnRate / Math.abs(k)),
                Math.sqrt(2 * c.decel * Math.max(0, remaining)));
    }

    private double slew(double prior, double goal, double dt) {
        if (prior * goal < 0) goal = 0;
        double diff = (Math.abs(goal) > Math.abs(prior) ? c.accel : c.decel) * dt;
        return prior + Math.max(-diff, Math.min(diff, goal - prior));
    }

    private double power(double speed) {
        return speed * c.pathPower / (speed >= 0 ? c.forwardMps : c.reverseMps);
    }

    private void drive(double v, double omega, double dt) {
        double l = v - omega * c.trackMeters / 2, r = v + omega * c.trackMeters / 2;
        double scale =
                Math.max(
                        1, Math.max(Math.max(l, r) / c.forwardMps, -Math.min(l, r) / c.reverseMps));
        left = slew(left, l / scale, dt);
        right = slew(right, r / scale, dt);
        double pl = power(left), pr = power(right);
        output = AutoDrive.mix((pl + pr) / 2, (pl - pr) / 2);
    }

    private double turn() {
        return Math.copySign(
                Math.min(
                        c.turnRate,
                        Math.min(
                                3 * Math.abs(headingError),
                                Math.sqrt(4 * c.decel * Math.abs(headingError) / c.trackMeters))),
                headingError);
    }

    void update(long ns, EncoderPose odom) {
        if (done || !fault.isEmpty()) return;
        double dt = (ns - last) * 1e-9;
        if (!odom.valid || !(dt > 0 && dt <= .5)) {
            abort(odom.valid ? "Tracker sample gap" : "Localization " + odom.fault);
            return;
        }
        last = ns;
        dt = Math.min(dt, .05);
        Pose2d pose = odom.getPose();
        double x = pose.xMeters, y = pose.yMeters, h = pose.headingRadians;
        double error;
        if (curve != null) {
            curve.project(x, y, c.lookaheadMeters);
            crossTrack = curve.crossTrack;
            progress = curve.distance / curve.length;
            targetX = curve.targetX;
            targetY = curve.targetY;
            error = curve.endDistance(x, y);
        } else {
            targetX = pivot.xMeters;
            targetY = pivot.yMeters;
            crossTrack = error = Math.hypot(x - targetX, y - targetY);
        }
        if (crossTrack > c.abortMeters) {
            abort("Path deviation exceeded");
            return;
        }
        double tolerance = c.positionTolerance * Route.IN;
        boolean arrived =
                error <= tolerance && (curve == null || curve.length - curve.distance <= tolerance);
        if (arrived || curve == null) {
            headingError = normalizeRadians(finalHeading - h);
            boolean aligned = Math.abs(headingError) <= c.headingTolerance;
            drive(0, aligned ? 0 : turn(), dt);
            if (arrived
                    && aligned
                    && left == 0
                    && right == 0
                    && Math.hypot(odom.vx, odom.vy) < .025
                    && Math.abs(odom.omega) < Math.toRadians(5)) {
                if (settled < 0) settled = ns;
                if (ns - settled >= 150000000L) {
                    done = true;
                    progress = 1;
                    output = WheelSpeeds.STOP;
                }
            } else settled = -1;
            return;
        }
        settled = -1;
        double dx = targetX - x, dy = targetY - y;
        double forward = dx * Math.cos(h) + dy * Math.sin(h);
        double lateral = -dx * Math.sin(h) + dy * Math.cos(h);
        double d2 = dx * dx + dy * dy;
        if (curve.length - curve.distance <= tolerance && (reverse ? -forward : forward) < 0) {
            abort("Endpoint overshoot");
            return;
        }
        if (d2 < 1e-12) {
            abort("Degenerate lookahead");
            return;
        }
        headingError = bearingError(dx, dy, h, reverse);
        // First rotate to put the carrot in the commanded half-plane.
        if (Math.abs(headingError) > Math.PI / 3) {
            drive(0, turn(), dt);
            return;
        }
        double k = curvature(lateral, d2);
        double v = Math.min(speedLimit(k, error), 2 * error) * (reverse ? -1 : 1);
        drive(v, v * k, dt);
    }
}
