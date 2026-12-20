package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;

import org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase;

/** Nominal field coordinates in inches. The starting wall and the loading zone are independent. */
final class VariantPath {
    final FieldRoute field;
    final boolean mirror;
    final MirrorPlan plan;
    final double startX, startY, p1X, p1Y, p2X, p2Y, parkX, parkY;
    private final double departure, corner;
    private final int parkMs;

    VariantPath(FieldRoute field) {
        this(field, false);
    }

    VariantPath(FieldRoute field, boolean competition) {
        this.field = field;
        mirror = field == FieldRoute.X || field == FieldRoute.Y;
        plan = competition && mirror ? new MirrorPlan(field.flipX) : null;
        if (plan != null) {
            startX = plan.x[0]; startY = plan.y[0];
            p1X = plan.x[1]; p1Y = plan.y[1];
            p2X = plan.x[2]; p2Y = plan.y[2];
            parkX = plan.x[4]; parkY = plan.y[4];
            parkMs = plan.ms[6];
            departure = plan.heading[1];
            corner = plan.heading[3];
            return;
        }
        // Keep the first straight parallel to V3 while clearing the start-wall FLOWER.
        double offset = mirror ? 1.076 : 0;
        startX = field.x(58.924 + offset);
        startY = field.y(7.7911);
        p1X = field.x(58.7151 + offset);
        p1Y = field.y(29.1077);
        p2X = field.x(32.6338);
        p2Y = field.y(41.4057);
        FieldRoute alliance = field.flipX ? FieldRoute.BOTH : FieldRoute.IDENTITY;
        parkMs = mirror ? 1080 : competition ? 2200 : PARK.driveMs;
        // Scale only the V3 straight. Ramp and taper remove 460/2 + 300/4 ms.
        double fraction = mirror ? 1 : (parkMs - 305.0) / (PARK.driveMs - 305.0);
        parkX = p2X + fraction * (alliance.x(10.9649) - p2X);
        parkY = p2Y + fraction * (alliance.y(97.3269) - p2Y);
        departure = reverseHeading(field.heading(REAR_TURN.heading), p2X - p1X, p2Y - p1Y);
        corner = reverseHeading(departure, parkX - p2X, parkY - p2Y);
    }

    private static double reverseHeading(double previous, double dx, double dy) {
        double chassis = Math.toDegrees(Math.atan2(-dy, -dx));
        return previous + Math.IEEEremainder(chassis - previous, 360);
    }

    double heading(Phase phase) {
        if (mirror) {
            if (phase == DEPART || phase == DRIVE_P2) return departure;
            if (phase == CORNER || phase == PARK) return corner;
        }
        return field.heading(phase.heading);
    }

    double power(Phase phase) {
        if (mirror && phase == CORNER) return Math.copySign(phase.power, corner - departure);
        if (mirror && phase == DEPART)
            return Math.copySign(phase.power, departure - heading(REAR_TURN));
        return field.power(phase);
    }

    int driveMs(Phase phase) {
        // Initial estimates from measured reverse profiles, see docs/competition-auto-variants.md.
        if (mirror && phase == DRIVE_P2) return 1520;
        if (phase == PARK) return parkMs;
        return phase.driveMs;
    }

    boolean reachesLoadingZone() {
        double wall = field.flipX ? 144 - parkX : parkX;
        double along = field.flipX ? 144 - parkY : parkY;
        if (!mirror && parkMs != PARK.driveMs) {
            // Partial overlap: check the rear body midpoint, excluding the camera.
            double angle = Math.toRadians(PARK.heading);
            wall -= 6.7911 * Math.cos(angle);
            along -= 6.7911 * Math.sin(angle);
        }
        return wall >= 0 && wall <= 11 && along >= 96 && along <= 120;
    }
}
