package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.junit.Assert.*;

import org.junit.Test;

/** Nominal screening only. Dimensions and diagram-derived boxes are not surveyed. */
public class FieldEnvelopeTest {
    private static final double HALF_LENGTH = 7.7911, HALF_WIDTH = 8;

    // Separating axes of the robot and an axis-aligned field rectangle.
    private static boolean overlaps(double dx, double dy, double c, double s, double w, double h) {
        double a = Math.abs(c), b = Math.abs(s);
        return Math.abs(dx) <= w + HALF_LENGTH*a + HALF_WIDTH*b
                && Math.abs(dy) <= h + HALF_LENGTH*b + HALF_WIDTH*a
                && Math.abs(dx*c + dy*s) <= HALF_LENGTH + w*a + h*b
                && Math.abs(dy*c - dx*s) <= HALF_WIDTH + w*b + h*a;
    }

    @Test public void nominalSweepIncludingPivots() {
        double[][] poses = {
            {58.924, 7.7911, 90},
            {58.7151, 29.1077, DRIVE_P1.heading},
            {58.7151, 29.1077, REAR_TURN.heading},
            {58.7151, 29.1077, DEPART.heading},
            {32.6338, 41.4057, DRIVE_P2.heading},
            {32.6338, 41.4057, CORNER.heading},
            {10.9649, 97.3269, PARK.heading}
        };
        for (FieldRoute f : FieldRoute.values()) {
            boolean flower = false, zone = false;
            for (int i = 1; i < poses.length; i++) {
                double[] a = poses[i-1], b = poses[i];
                for (int j = 0; j <= 1000; j++) {
                    double t = j / 1000.0;
                    double x = f.x(a[0] + t*(b[0]-a[0])), y = f.y(a[1] + t*(b[1]-a[1]));
                    double angle = Math.toRadians(f.heading(a[2] + t*(b[2]-a[2])));
                    double c = Math.cos(angle), s = Math.sin(angle);
                    double rx = HALF_LENGTH*Math.abs(c) + HALF_WIDTH*Math.abs(s);
                    double ry = HALF_LENGTH*Math.abs(s) + HALF_WIDTH*Math.abs(c);
                    assertTrue(Math.min(x, 144-x) >= rx - 1e-8);
                    assertTrue(Math.min(y, 144-y) >= ry - 1e-8);
                    assertTrue(Math.abs(x-72) >= rx);
                    assertFalse(overlaps(x-72, y-72, c, s, 49.46/2, 38.95/2));
                    flower |= overlaps(x-3, y-48, c, s, 3, 3)
                            || overlaps(x-141, y-96, c, s, 3, 3)
                            || overlaps(x-48, y-141, c, s, 3, 3)
                            || overlaps(x-96, y-3, c, s, 3, 3);
                    zone = overlaps(x-(f.flipX ? 138.5 : 5.5), y-(f.flipX ? 36 : 108), c, s, 5.5, 12);
                    if (i == 1 && j == 0) assertFalse(zone);
                }
            }
            assertEquals(f.name(), f == FieldRoute.X || f == FieldRoute.Y, flower);
            assertEquals(f.name(), f.reachesLoadingZone(), zone);
        }
    }
}
