package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;

import com.pedropathing.geometry.Pose;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.paths.Path;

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
    double frontCommonTicks, peakCommonTicks, scrubSpreadM;
    private double lineHeading;
    private final int[] pivotTravel = new int[3], poweredTravel = new int[3];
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

    // Choose the nearer chassis orientation for this segment. With either
    // orientation allowed at PARK the same choice at the corner minimizes total yaw.
    double advance() {
        path++;
        double bearing = targetBearing();
        direction = Math.abs(normalizeRadians(bearing - heading)) > Math.PI / 2 ? -1 : 1;
        return normalizeRadians(bearing + (direction < 0 ? Math.PI : 0));
    }

    private double targetBearing() {
        Pose target = SafeMission.POINTS[path];
        return Math.atan2(target.getY() * Route.IN - y, target.getX() * Route.IN - x);
    }

    // After the pivot, freeze one line from the continuous estimate to the
    // original field endpoint. Never move the endpoint during braking/recovery.
    private void correctedLine() {
        Pose from = SafeMission.POINTS[path - 1], to = SafeMission.POINTS[path];
        lineHeading = targetBearing();
        double drift = Math.hypot(x - from.getX() * Route.IN, y - from.getY() * Route.IN);
        if (drift > 240 * scale || Math.abs(normalizeRadians(lineHeading - to.getHeading())) > Math.toRadians(10)) {
            fault = "Waypoint correction limit";
            return;
        }
        Pose origin = new Pose(x / Route.IN, y / Route.IN, heading);
        paths[path] = new PedroBridge(new Path(new BezierLine(origin, to)));
        if (!(paths[path].length / scale <= 5000)) fault = "Corrected leg travel limit";
        project();
    }

    void monitorPivot(boolean enabled) {
        if (enabled) {
            frontCommonTicks = 0;
            java.util.Arrays.fill(pivotTravel, 0);
            java.util.Arrays.fill(poweredTravel, 0);
        }
        pivoting = enabled;
        pivotX = x;
        pivotY = y;
        if (!enabled && segment == null && path > 1) correctedLine();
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
        sample(ticks, yaw, true);
    }

    void sample(int[] ticks, double yaw, boolean powered) {
        if (path == 0 || !fault.isEmpty()) return;
        if (localized) {
            double dh = normalizeRadians(yaw - previousYaw);
            double ds = MotionPrimitive.forwardTicks(ticks[0] - previous[0],
                    ticks[1] - previous[1], ticks[2] - previous[2]) * scale * EncoderPose.sinc(dh / 2);
            if (segment == null && pivoting) {
                // Opposite front wheel rotation cancels in the common component.
                // It is a noisy longitudinal proxy. Lateral scrub is unobservable.
                double common = ((ticks[0] - previous[0]) + (double)(ticks[1] - previous[1])) / 2;
                double pivotDs = common * scale * EncoderPose.sinc(dh / 2);
                // Accumulated disagreement with the three-wheel model, not a
                // statistical accuracy claim or a bound on lateral displacement.
                scrubSpreadM += Math.abs(ds - pivotDs);
                ds = pivotDs;
                frontCommonTicks += common;
                peakCommonTicks = Math.max(peakCommonTicks, Math.abs(frontCommonTicks));
                int max = 0, maxPowered = 0;
                for (int i = 0; i < 3; i++) {
                    int travel = Math.abs(ticks[i] - previous[i]);
                    pivotTravel[i] += travel;
                    // Still wheels cannot be stalled by a zero command. Keep
                    // all samples for the independent displacement/travel caps.
                    if (powered) poweredTravel[i] += travel;
                    maxPowered = Math.max(maxPowered, poweredTravel[i]);
                    max = Math.max(max, pivotTravel[i]);
                }
                // Policy bounds, not a model of centre displacement. Allow front
                // speed asymmetry on long pivots, cap both common and total travel.
                double front = (pivotTravel[0] + pivotTravel[1]) * .5;
                if (Math.abs(frontCommonTicks) > Math.min(180, 40 + .06 * front))
                    fault = "Pivot front common travel";
                else if (max > 3000) fault = "Pivot wheel travel";
                else if (maxPowered > 120) {
                    for (int i = 0; i < 3; i++)
                        if (poweredTravel[i] * 6 < maxPowered) fault = "Pivot stalled encoder " + i;
                }
            }
            x += ds * Math.cos(heading + dh / 2);
            y += ds * Math.sin(heading + dh / 2);
            heading = normalizeRadians(heading + dh);
        }
        System.arraycopy(ticks, 0, previous, 0, 3);
        previousYaw = yaw;
        localized = true;
        if (segment == null && pivoting) {
            error = paths[path].endDistance(x, y);
            return;
        }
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
        if (segment == null && path > 1) {
            // Do not pivot toward a noisy point a few ticks away. Extend the
            // tangent for steering only, retaining the real stopping distance.
            double cross = -(x - pivotX) * Math.sin(lineHeading) + (y - pivotY) * Math.cos(lineHeading);
            double course = lineHeading - Math.atan2(cross, 400 * scale);
            steering = normalizeRadians(course - heading - (direction < 0 ? Math.PI : 0));
        } else {
            steering = PathTracker.bearingError(curve.targetX - x, curve.targetY - y, heading, false);
        }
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
        if (path > 1)
            return ((to.getX() * Route.IN - x) * Math.cos(lineHeading)
                    + (to.getY() * Route.IN - y) * Math.sin(lineHeading)) / scale;
        double dx = (to.getX() - from.getX()) * Route.IN;
        double dy = (to.getY() - from.getY()) * Route.IN;
        return ((to.getX() * Route.IN - x) * dx + (to.getY() * Route.IN - y) * dy)
                / (paths[path].length * scale);
    }

    double remainingTicks() { return (paths[path].length - paths[path].distance) / scale; }
}
