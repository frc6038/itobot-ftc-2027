package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.geometry.*;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.localization.Pose2d;

final class Route {
    static final double IN = .0254;

    static Pose point(double x, double y, double degrees) {
        return new Pose(x, y, Math.toRadians(degrees));
    }

    static final Pose[] RED = {
        point(57.0443, 7.7911, 90),
        point(57.2531, 28.8989, 89.4331),
        point(21.8777, 46.105, 124.0065),
        point(16.0297, 46.0005, -178.9768),
        point(26.8902, 111.1114, 87.1579),
        point(56.3911, 123.9039, 23.4429),
        point(56.6522, 108.7096, -89.0156),
        point(11.8526, 106.7255, -177.4641)
    };
    static final Pose C2 = new Pose(37.5709, 22.8446), C4 = new Pose(25.1434, 75.9254);

    // The original RED headings point down the launch ray. Only the scoring chassis faces away.
    static double shootingHeading(int waypoint) {
        if (waypoint != 1 && waypoint != 6) throw new IllegalArgumentException("Not a scoring pose");
        return org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians(
                RED[waypoint].getHeading() + Math.PI);
    }

    static Pose2d meters(Pose p) {
        return new Pose2d(p.getX() * IN, p.getY() * IN, p.getHeading());
    }

    static Pose inches(Pose2d p) {
        return new Pose(p.xMeters / IN, p.yMeters / IN, p.headingRadians);
    }

    // Reference uses RED[i-1]. Execution uses the bounded measured connection, including A and B.
    static Pose startFor(int i, boolean direct) {
        return i == 4 ? RED[2].withHeading(Math.PI) : RED[i == 6 && direct ? 4 : i - 1];
    }

    static Path path(int i, Pose start) {
        Pose end = RED[i];
        Path p =
                new Path(
                        i == 2 || i == 4
                                ? new BezierCurve(start, i == 2 ? C2 : C4, end)
                                : new BezierLine(start, end));
        return p;
    }
}
