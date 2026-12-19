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
                assertTrue(w.frontLeft * sign >= 0 && Math.abs(w.frontLeft) <= 1.0);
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

    @Test public void bothDirectionsReachFullEffortBeforeStartupWatchdogAndObeyRelease() {
        for (int sign : new int[]{-1, 1}) {
            MotionPrimitive.Straight run = armed(sign);
            double last = 0;
            for (int i = 17; i <= 41; i++) {
                WheelSpeeds w = run.step(i * DT, new int[3], 3.13, sign);
                AutoDrive.check(w);
                double power = sign * w.frontLeft;
                assertTrue(power >= last && power - last <= .044001);
                assertEquals(w.frontLeft, w.frontRight, 0);
                last = power;
            }
            assertEquals(1, last, 0);
            assertSame(WheelSpeeds.STOP, run.step(42 * DT, new int[3], 3.13, 0));
            assertEquals("Operator abort", run.state);
        }
    }

    @Test public void fasterPlantTapersBeforeBrakingAndSettlesBothWays() {
        // Synthetic velocity response spanning the two recorded coast estimates.
        for (int sign : new int[]{-1, 1}) for (double decel : new double[]{2237, 2991}) {
            MotionPrimitive.Straight run = armed(sign);
            double x = 0, velocity = 0, peak = 0;
            boolean tapered = false;
            for (int i = 17; i < 200 && !run.done; i++) {
                int pos = (int)Math.round(x);
                WheelSpeeds w = run.step(i * DT, new int[]{pos,pos,pos}, 3.13, sign);
                AutoDrive.check(w);
                double power = sign * w.frontLeft;
                peak = Math.max(peak, power);
                if (power > 0 && power < peak / 2) tapered = true;
                if (run.braking) assertSame(WheelSpeeds.STOP, w);
                velocity += Math.max(-.02 * decel, Math.min(.02 * decel, power * 1675 - velocity));
                x += sign * .02 * velocity;
            }
            assertTrue(peak > .30 && tapered);
            assertTrue(run.state + " position=" + run.position, run.settled);
            assertEquals(sign * 400, run.position, 40);
        }
    }
}
