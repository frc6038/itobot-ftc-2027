package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.FlowerCycle.*;
import static org.junit.Assert.*;
import org.junit.Test;

/** Inches. Conservative projected rectangle and full pivot disk, not an underpass model. */
public class FlowerGeometryTest {
    private static final double FRONT = 7.7911, HALF_WIDTH = 8;
    private static final double RADIUS = Math.hypot(FRONT, HALF_WIDTH);

    private double reach(double angle) {
        return FRONT*Math.abs(Math.cos(angle)) + HALF_WIDTH*Math.abs(Math.sin(angle));
    }

    @Test public void calibratedGeometryAndCorrectedEndpoint() {
        double[] lengths = {21.31762357,27.87168511,17.78380816,14.60490274};
        double[] headings = {270.56147346,179.21963275,90.69495816,181.39082168};
        for (int i=0; i<4; i++) {
            assertEquals(lengths[i],distance(i),1e-8);
            assertEquals(headings[i],Math.toDegrees(course(i)),1e-8);
        }
        assertEquals(792.279536,distance(0)/IN_PER_TICK,1e-6);
        assertEquals(16.0297,X[4],1e-8);
        assertEquals(46.91530931,Y[4],1e-8);
        double projection = reach(course(3));
        assertEquals(-2.064181,11.9188-projection-6,1e-6);
        assertEquals(8.046719,X[4]-projection,1e-6);
        assertEquals(2.046719,X[4]-projection-6,1e-6);
        assertTrue(distance(3) > 5.85);
    }

    @Test public void outboundAndReturnSweepAndStartConflict() {
        for (int i=0; i<4; i++) {
            for (int j=0; j<=1000; j++) {
                // The return retraces the same poses in reverse with identical chassis yaw.
                double t = j/1000.0;
                double x = X[i]+t*(X[i+1]-X[i]), y = Y[i]+t*(Y[i+1]-Y[i]);
                double rx = reach(course(i)), ry = reach(course(i)-Math.PI/2);
                assertTrue(x-rx > 6 && x+rx < 72 && y+ry < 144);
                assertTrue(x+rx < 47.27 || y+ry < 52.525);
                // Both left-side FLOWER and audience-wall FLOWER stay outside.
                assertTrue(x+rx < 93);
                assertTrue(y-ry >= (i == 0 ? -.078022 : 0));
            }
        }
        assertEquals(0,Y[0]-FRONT,1e-9);
        assertEquals(-.078021,Y[0]-reach(course(0)-Math.PI/2),1e-6);
        // Alignment at the wall would sweep even farther outside.
        assertEquals(-1.493, Y[0]-reach(Math.toRadians(12)),.001);
        assertFalse(new Acceptance().sweptClear);
    }

    @Test public void everyReturnPivotNeedsMeasuredDeployedRadius() {
        // Bound the entire swept lift (including deployment at P3) by a disk.
        // Nearest wall, centerline, left FLOWER and central frame constrain the radius.
        double[] limits = {13.2849,28.29281529,17.44983505};
        for (int i=3; i>=1; i--) {
            double x = X[i], y = Y[i];
            double flower = Math.hypot(x-6,Math.max(0,45-y));
            double frame = Math.hypot(Math.max(0,47.27-x),52.525-y);
            double limit = Math.min(Math.min(y,72-x),Math.min(flower,frame));
            assertEquals(limits[i-1],limit,1e-8);
            assertTrue(RADIUS < limit);
            for (int j=0; j<=1000; j++) {
                double h = course(i)+(course(i-1)-course(i))*j/1000;
                assertTrue(reach(h) <= RADIUS && reach(h-Math.PI/2) <= RADIUS);
            }
        }
        assertTrue(RADIUS+2.2 > limits[0]);
    }
}
