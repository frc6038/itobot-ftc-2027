package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.junit.Assert.*;

import org.junit.Test;

/** Nominal screening only. All dimensions include protrusions and require measurement. */
public class FieldEnvelopeTest {
    // Example body and a centered 3 x 1 inch rear camera beyond the body.
    // Also sweep the original full rectangle including both rear corners.
    // Longitudinal coordinates are relative to the drive pivot, positive forward.
    private static final double[][] PARTS = {
        {-6.7911, 7.7911, 8}, {-7.7911, -6.7911, 1.5}, {-7.7911, 7.7911, 8}
    };

    private static final class Box {
        final double x, y, c, s, length, width, rx, ry;

        Box(double px, double py, double angle, double rear, double front, double halfWidth) {
            c = Math.cos(angle);
            s = Math.sin(angle);
            x = px + (front+rear)*c/2;
            y = py + (front+rear)*s/2;
            length = (front-rear)/2;
            width = halfWidth;
            rx = length*Math.abs(c) + width*Math.abs(s);
            ry = length*Math.abs(s) + width*Math.abs(c);
        }

        // Separating axes of the robot part and an axis-aligned field rectangle.
        boolean overlaps(double cx, double cy, double w, double h) {
            double dx = x-cx, dy = y-cy;
            double a = Math.abs(c), b = Math.abs(s);
            return Math.abs(dx) <= w + rx && Math.abs(dy) <= h + ry
                    && Math.abs(dx*c + dy*s) <= length + w*a + h*b
                    && Math.abs(dy*c - dx*s) <= width + w*b + h*a;
        }

        boolean flower() {
            return overlaps(3, 48, 3, 3) || overlaps(141, 96, 3, 3)
                    || overlaps(48, 141, 3, 3) || overlaps(96, 3, 3, 3);
        }

        boolean inside() {
            return Math.min(x, 144-x) >= rx - 1e-8 && Math.min(y, 144-y) >= ry - 1e-8;
        }
    }

    @Test public void rejectUnshiftedMirrorStartAndLongerCamera() {
        for (FieldRoute f : new FieldRoute[]{FieldRoute.X, FieldRoute.Y}) {
            double angle = Math.toRadians(f.heading(90));
            assertTrue(new Box(f.x(58.924), f.y(7.7911), angle, -6.7911, 7.7911, 8).flower());
            assertFalse(new Box(f.x(60), f.y(7.7911), angle, -8, -6.7911, 1.5).inside());
        }
    }

    @Test public void sideParkBothAlliancesAndFinalZoneGap() {
        for (FieldRoute f : new FieldRoute[]{FieldRoute.IDENTITY,FieldRoute.BOTH}) {
            SidePark.Run r = new SidePark.Run(f,0);
            for (int i=0;i<2;i++) {
                for (int j=0;j<=1000;j++) {
                    double t = j/1000.0;
                    double x = r.x[i]+t*(r.x[i+1]-r.x[i]);
                    double y = r.y[i]+t*(r.y[i+1]-r.y[i]);
                    for (double[] part : PARTS) {
                        Box b = new Box(x,y,r.initial+r.trim[i],part[0],part[1],part[2]);
                        assertTrue(b.inside());
                        assertTrue(Math.min(b.x,144-b.x)-b.rx > 1.72);
                        assertFalse(b.flower());
                        assertFalse(b.overlaps(72,72,49.46/2,38.95/2));
                        if (i==1 && j==1000)
                            assertFalse(b.overlaps(f.flipX ? 138.5 : 5.5,f.flipX ? 36 : 108,5.5,12));
                    }
                }
            }
        }
    }

    @Test public void mirrorAllianceGeometry() {
        MirrorPlan red = new MirrorPlan(false), blue = new MirrorPlan(true);
        assertTrue(new Box(58.7151,136.2089,Math.PI/2,-7.7911,7.7911,8).flower());
        assertFalse(new Box(58.7151,141.5,Math.PI/2,-7.7911,7.7911,8).inside());
        assertArrayEquals(new int[]{800,4200,1080,2600,1420,4900,1380},red.ms);
        for (int i=0;i<5;i++) {
            assertEquals(144,red.x[i]+blue.x[i],1e-8);
            assertEquals(144,red.y[i]+blue.y[i],1e-8);
            if (i<4) assertEquals(180,blue.heading[i]-red.heading[i],1e-8);
        }
    }

    @Test public void nominalSweepIncludingPivots() {
        for (FieldRoute f : FieldRoute.values()) sweep(f, false);
    }

    @Test public void redDirectFrontWallContactAndReverseSweep() {
        VariantPath p = CompetitionVariant.RED_PARK.path;
        Box body = new Box(p.startX, p.startY, Math.toRadians(270), -6.7911, 7.7911, 8);
        assertEquals(0, body.y - body.ry, 1e-8);
        assertFalse(new Box(p.startX, p.startY, Math.toRadians(270), -6.7911, 8, 8).inside());
        for (FieldRoute f : FieldRoute.values()) sweep(f, true);
    }

    private void sweep(FieldRoute f, boolean direct) {
        VariantPath p = new VariantPath(f, direct);
        if (!p.mirror) {
            Box envelope = new Box(p.parkX, p.parkY, Math.toRadians(p.heading(PARK)), -7.7911, 7.7911, 8);
            assertEquals(direct ? 2.758952 : .690322, Math.min(envelope.x, 144-envelope.x) - envelope.rx, 1e-6);
        }
        double[][] poses = {
            {p.startX, p.startY, f.heading(direct ? 270 : 90)},
            {p.p1X, p.p1Y, f.heading(DRIVE_P1.heading + (direct ? 180 : 0))},
            {p.p1X, p.p1Y, p.heading(REAR_TURN)},
            {p.p1X, p.p1Y, p.heading(DEPART)},
            {p.p2X, p.p2Y, p.heading(DRIVE_P2)},
            {p.p2X, p.p2Y, p.heading(CORNER)},
            {p.parkX, p.parkY, p.heading(PARK)}
        };
        if (p.plan != null) {
            MirrorPlan m = p.plan;
            poses = new double[8][3];
            poses[0] = new double[]{m.x[0],m.y[0],m.initial};
            for (int j=1; j<=7; j++) {
                int point = (j+1)/2;
                poses[j] = new double[]{m.x[point],m.y[point],m.target(j-1)};
            }
        }
        for (int i = 1; i < poses.length; i++) {
            double[] a = poses[i-1], b = poses[i];
            for (int j = 0; j <= 1000; j++) {
                double t = j / 1000.0;
                double x = a[0] + t*(b[0]-a[0]), y = a[1] + t*(b[1]-a[1]);
                double angle = Math.toRadians(a[2] + t*(b[2]-a[2]));
                boolean zone = false;
                for (double[] part : PARTS) {
                    Box box = new Box(x, y, angle, part[0], part[1], part[2]);
                    assertTrue(box.inside());
                    assertTrue(Math.abs(box.x-72) >= box.rx);
                    assertFalse(box.overlaps(72, 72, 49.46/2, 38.95/2));
                    assertFalse(box.flower());
                    if (part == PARTS[0]) zone = box.overlaps(f.flipX ? 138.5 : 5.5, f.flipX ? 36 : 108, 5.5, 12);
                }
                if (i == 1 && j == 0) assertFalse(zone);
                if (i == poses.length-1 && j == 1000) assertTrue(zone);
            }
        }
        assertTrue(p.reachesLoadingZone());
    }
}
