package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.junit.Test;

public class StraightTickRunTest {
    private static final long DT = 20_000_000L;

    private MotionPrimitive.Straight armed(int sign) {
        MotionPrimitive.Straight run = new MotionPrimitive.Straight();
        for (int i = 0; i < 16; i++)
            assertSame(WheelSpeeds.STOP, run.step(i * DT, new int[3], 3.13, 0));
        assertTrue(run.ready);
        run.step(16 * DT, new int[3], 3.13, sign);
        return run;
    }

    @Test
    public void bothDirectionsBrakeSettleAndNeverRestart() {
        for (int sign : new int[] {1, -1}) {
            MotionPrimitive.Straight run = armed(sign);
            int x = 0;
            boolean stopped = false;
            for (int i = 17; i < 200 && !run.done; i++) {
                WheelSpeeds w = run.step(i * DT, new int[]{x,x,x}, 3.13, sign);
                AutoDrive.check(w);
                assertEquals(w.frontLeft, w.frontRight, 0);
                assertTrue(w.frontLeft * sign >= 0 && Math.abs(w.frontLeft) <= .30);
                if (w == WheelSpeeds.STOP) stopped = true;
                else {
                    assertFalse(stopped);
                    x += sign * 4;
                }
            }
            assertEquals("Settled", run.state);
            assertTrue(Math.abs(run.position - sign * 400) <= 40);
            assertSame(WheelSpeeds.STOP, run.step(201 * DT, new int[3], 0, sign));
        }
    }

    @Test
    public void correctsWrappedHeadingInBothDirectionsAndAbortsOnRelease() {
        for (int sign : new int[] {1,-1}) {
            MotionPrimitive.Straight run = armed(sign);
            WheelSpeeds w = run.step(17 * DT, new int[3], -3.13, sign);
            AutoDrive.check(w);
            assertTrue(w.frontLeft > w.frontRight);
            assertSame(WheelSpeeds.STOP, run.step(18 * DT, new int[3], -3.13, 0));
            assertTrue(run.done);
        }
    }

    @Test
    public void rejectsMissingDataStallReversalAndStaleLoop() {
        MotionPrimitive.Straight run = armed(1);
        for (int i = 17; i <= 46; i++) run.step(i * DT, new int[3], 3.13, 1);
        assertTrue(run.done && run.state.contains("Stall"));
        for (int[] bad : new int[][] {null, new int[4], {-6,0,0}, {80,80,80}, {22,0,-22}}) {
            run = armed(1);
            assertSame(WheelSpeeds.STOP, run.step(17 * DT, bad, 3.13, 1));
            assertTrue(run.done);
        }
        for (double yaw : new double[]{Double.NaN, 1}) {
            run = armed(1);
            run.step(17 * DT, new int[3], yaw, 1);
            assertTrue(run.done);
        }
        run = armed(1);
        run.step(25 * DT, new int[3], 3.13, 1);
        assertTrue(run.done);
    }
}
