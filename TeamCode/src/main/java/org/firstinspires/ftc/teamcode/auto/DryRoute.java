package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.pedropathing.geometry.Pose;

/** RED field, metres and CCW radians. No speed or track-width calibration is inferred. */
final class DryRoute {
    enum Segment {
        MEASURE(0, 0, false), P1(1, 1, true), P4_P5(4, 5, false),
        P6(6, 6, true), PARK(7, 7, false), P4(4, 4, false), P5(5, 5, false);

        final int first, last;
        final boolean align;
        Segment(int first, int last, boolean align) {
            this.first = first;
            this.last = last;
            this.align = align;
        }

        Pose origin() {
            if (this == PARK) return Route.RED[6].withHeading(Route.shootingHeading(6));
            return first == 0 ? Route.RED[0] : Route.startFor(first, false);
        }
    }

    final Segment segment;
    final double scale;
    private final PedroBridge[] paths;
    private final int[] previous = new int[3];
    private boolean localized, driven, finalPivot, pivoting;
    private double previousYaw, pivotX, pivotY;
    double frontCommonTicks, peakCommonTicks;
    private final int[] pivotTravel = new int[3];
    int path, direction = 1;
    double x, y, heading, progress, error, steering;
    String fault = "";

    static double measuredScale(int mm, double ticks) {
        return ticks >= 360 && ticks <= 440 && mm >= 100 && mm <= 600
                ? mm * .001 / ticks : Double.NaN;
    }

    // Continuous SAFE route. Retain one encoder history even while aiming at P1.
    DryRoute(double scale) {
        this.scale = scale;
        segment = null;
        path = 1;
        Pose origin = SafeMission.POINTS[0];
        x = origin.getX() * Route.IN;
        y = origin.getY() * Route.IN;
        heading = origin.getHeading();
        paths = new PedroBridge[4];
        for (int i = 1; i <= 3; i++) {
            paths[i] = new PedroBridge(SafeMission.line(i));
            if (!(paths[i].length / scale > 0 && paths[i].length / scale <= 5000))
                fault = "Check MEASURE and leg travel limit";
        }
    }

    void advance() {
        // Start each SAFE line in its own local frame. The incoming endpoint
        // and scrub are uncertain, so never steer back to an inferred global pose.
        x = SafeMission.POINTS[path].getX() * Route.IN;
        y = SafeMission.POINTS[path].getY() * Route.IN;
        path++;
        project();
    }

    void monitorPivot(boolean enabled) {
        if (enabled) {
            frontCommonTicks = 0;
            java.util.Arrays.fill(pivotTravel, 0);
        }
        pivoting = enabled;
        pivotX = x;
        pivotY = y;
    }

    DryRoute(Segment segment, int mm, double measuredTicks) {
        this.segment = segment;
        path = segment.first;
        Pose origin = segment.origin();
        x = origin.getX() * Route.IN;
        y = origin.getY() * Route.IN;
        heading = origin.getHeading();
        scale = path == 0 ? Double.NaN : measuredScale(mm, measuredTicks);
        paths = new PedroBridge[segment.last + 1];
        if (path == 0) return;
        // Input bounds for one settled 400-tick trial, not robot geometry.
        if (!Double.isFinite(scale)) {
            fault = "Measure first and enter actual travel in mm";
            return;
        }
        for (int i = path; i <= segment.last; i++) {
            paths[i] = new PedroBridge(Route.path(i, Route.startFor(i, false)));
            if (paths[i].length / scale > 5000) fault = "Leg exceeds diagnostic travel limit";
        }
    }

    void sample(int[] ticks, double yaw) {
        if (path == 0 || !fault.isEmpty()) return;
        if (localized) {
            double dh = normalizeRadians(yaw - previousYaw);
            double ds = MotionPrimitive.forwardTicks(ticks[0] - previous[0],
                    ticks[1] - previous[1], ticks[2] - previous[2]) * scale * EncoderPose.sinc(dh / 2);
            if (segment == null && pivoting) {
                // Wheel scrub is not field translation. Use front common motion only
                // as a veto, including coast and vision, never as measured XY.
                frontCommonTicks += ((ticks[0] - previous[0]) + (double)(ticks[1] - previous[1])) / 2;
                peakCommonTicks = Math.max(peakCommonTicks, Math.abs(frontCommonTicks));
                int max = 0;
                for (int i = 0; i < 3; i++) {
                    pivotTravel[i] += Math.abs(ticks[i] - previous[i]);
                    max = Math.max(max, pivotTravel[i]);
                }
                // Policy bounds, not a model of centre displacement. Allow front
                // speed asymmetry on long pivots, cap both common and total travel.
                double front = (pivotTravel[0] + pivotTravel[1]) * .5;
                if (Math.abs(frontCommonTicks) > Math.min(180, 40 + .06 * front))
                    fault = "Pivot front common travel";
                else if (max > 3000) fault = "Pivot wheel travel";
                else if (max > 120) {
                    for (int i = 0; i < 3; i++)
                        if (pivotTravel[i] * 6 < max) fault = "Pivot stalled encoder " + i;
                }
            } else {
                x += ds * Math.cos(heading + dh / 2);
                y += ds * Math.sin(heading + dh / 2);
            }
            heading = normalizeRadians(heading + dh);
        }
        System.arraycopy(ticks, 0, previous, 0, 3);
        previousYaw = yaw;
        localized = true;
        project();
        if (segment != null && pivoting && Math.hypot(x - pivotX, y - pivotY) > 40 * scale)
            fault = "Pivot displacement outside tolerance: inspect FL/RL";
    }

    private void project() {
        PedroBridge curve = paths[path];
        // Project the measured pose onto the original curve, never rebuild it from drift.
        curve.project(x, y, Math.min(curve.length, 400 * scale));
        progress = curve.distance / curve.length;
        error = curve.endDistance(x, y);
        steering = PathTracker.bearingError(curve.targetX - x, curve.targetY - y, heading, false);
        if (curve.crossTrack > 60 * scale) fault = "Path deviation";
    }

    private MotionPrimitive pivot(double angle) {
        monitorPivot(true);
        direction = angle > 0 ? 1 : -1;
        return new MotionPrimitive.Turn(Math.abs(angle));
    }

    /** Called only at rest. Pivot onto the tangent, drive, then verify the RED endpoint pose. */
    MotionPrimitive next(MotionPrimitive previousMotion) {
        if (path == 0) return previousMotion.settled ? null : previousMotion;
        if (!fault.isEmpty()) return null;
        pivoting = false;
        if (!driven) {
            if (Math.abs(steering) > Math.toRadians(3)) {
                if (previousMotion instanceof MotionPrimitive.Turn && previousMotion.settled) {
                    fault = "Entry heading outside tolerance";
                    return null;
                }
                return pivot(steering);
            }
            driven = true;
            direction = 1;
            return new MotionPrimitive.Straight(this);
        }
        if (error > 40 * scale || paths[path].length - paths[path].distance > 40 * scale) {
            fault = "Endpoint displacement outside tolerance";
            return null;
        }
        double goal = segment.align ? Route.shootingHeading(path) : Route.RED[path].getHeading();
        double residual = normalizeRadians(goal - heading);
        if (Math.abs(residual) > Math.toRadians(3)) {
            if (!finalPivot) {
                finalPivot = true;
                return pivot(residual);
            }
            fault = "Endpoint heading outside tolerance";
            return null;
        }
        if (path == segment.last) return null;
        path++;
        driven = finalPivot = false;
        project();
        return next(null);
    }

    boolean safeStraight() { return segment == null; }

    // SAFE legs are lines. The monotone path projection cannot report a rollback
    // or a negative residual after crossing the endpoint plane.
    double signedLineTicks() {
        Pose from = SafeMission.POINTS[path - 1], to = SafeMission.POINTS[path];
        double dx = (to.getX() - from.getX()) * Route.IN;
        double dy = (to.getY() - from.getY()) * Route.IN;
        return ((to.getX() * Route.IN - x) * dx + (to.getY() * Route.IN - y) * dy)
                / (paths[path].length * scale);
    }

    double remainingTicks() { return (paths[path].length - paths[path].distance) / scale; }
}
