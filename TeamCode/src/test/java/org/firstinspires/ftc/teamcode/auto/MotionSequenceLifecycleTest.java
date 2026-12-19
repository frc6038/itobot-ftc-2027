package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.math.AngleMath;
import org.junit.Test;

public class MotionSequenceLifecycleTest {
    private static final long DT = 20_000_000L;

    private MotionSequence armed(MotionSequence.Scenario scenario) {
        MotionSequence s = new MotionSequence(scenario);
        for (int i = 0; i < 16; i++)
            assertSame(WheelSpeeds.STOP, s.step(i * DT, new int[3], 3.12, true, false, false));
        assertTrue(s.released);
        s.step(16 * DT, new int[3], 3.12, false, true, false);
        assertTrue(s.active);
        return s;
    }

    @Test
    public void everyScenarioSettlesInOrderAcrossYawWrap() {
        for (MotionSequence.Scenario scenario : MotionSequence.Scenario.values()) {
            MotionSequence s = armed(scenario);
            double left = 0, right = 0, yaw = 3.12, dl = 0, dr = 0;
            int completed = 0;
            for (int i = 17; i < 1500 && !s.done; i++) {
                int l = (int) Math.round(left), r = (int) Math.round(right);
                WheelSpeeds w = s.step(i * DT, new int[]{l, r, l},
                        AngleMath.normalizeRadians(yaw), false, true, false);
                assertEquals(completed, s.index);
                AutoDrive.check(w);
                double limit = s.leg().radians == 0 ? .30 : .90;
                assertTrue(Math.max(Math.abs(w.frontLeft), Math.abs(w.frontRight)) <= limit);
                if (s.motion.settled) {
                    assertSame(WheelSpeeds.STOP, w);
                    if (s.leg().radians != 0)
                        assertEquals(s.leg().radians * s.leg().sign, s.motion.turn, Math.toRadians(3));
                    completed++;
                }
                // Synthetic paired wheels, 20 ms samples. No physical calibration implied.
                dl += Math.max(-1, Math.min(1, w.frontLeft * 20 - dl));
                dr += Math.max(-1, Math.min(1, w.frontRight * 20 - dr));
                left += dl;
                right += dr;
                yaw += (dr - dl) / 1020;
            }
            assertTrue(s.done);
            assertEquals(scenario + " " + s.motion.position + " " + s.motion.turn + " " + s.motion.state, scenario.legs.length, completed);
            assertSame(WheelSpeeds.STOP, s.step(31_000_000_000L, null, 0, false, true, false));
        }
    }

    @Test
    public void heldAtStartCannotArmAndAbortLatches() {
        MotionSequence s = new MotionSequence(MotionSequence.Scenario.SQUARE);
        for (int i = 0; i < 40; i++)
            assertSame(WheelSpeeds.STOP, s.step(i * DT, new int[3], 0, false, true, false));
        assertFalse(s.active);
        for (boolean b : new boolean[]{true, false}) {
            s = armed(MotionSequence.Scenario.CORNER);
            assertSame(WheelSpeeds.STOP, s.step(17 * DT, new int[3], 3.12, false, b, b));
            assertTrue(s.done);
            assertSame(WheelSpeeds.STOP, s.step(18 * DT, new int[3], 3.12, false, true, false));
            assertEquals(0, s.index);
        }
    }

    @Test
    public void turnLimitsRampAndRejectsStallWrongDirectionAndBadImu() {
        MotionSequence s = armed(MotionSequence.Scenario.LEFT_90);
        WheelSpeeds w = s.step(17 * DT, new int[3], 3.12, false, true, false);
        assertTrue(w.frontLeft < 0 && w.frontRight <= .040001);
        double peak = 0;
        for (int i = 18; i <= 71; i++) {
            w = s.step(i * DT, new int[3], 3.12, false, true, false);
            peak = Math.max(peak, w.frontRight);
            assertTrue(w.frontRight <= .90);
        }
        assertEquals(.90, peak, 0);
        assertSame(WheelSpeeds.STOP, w);
        assertTrue(s.done && !s.motion.settled);
        assertEquals("No IMU turn response", s.motion.state);
        for (double heading : new double[]{3.04, Double.NaN, 0}) {
            s = armed(MotionSequence.Scenario.LEFT_180);
            assertSame(WheelSpeeds.STOP, s.step(17 * DT, new int[3], heading, false, true, false));
            assertTrue(s.done && !s.motion.settled);
        }
        s = armed(MotionSequence.Scenario.RIGHT_90);
        s.step(17 * DT, new int[]{-9, 9, -9}, 3.11, false, true, false);
        assertTrue(s.done && s.motion.state.contains("Reversed"));
    }

    @Test
    public void releaseBetweenLegsPreventsNextMotion() {
        MotionSequence s = armed(MotionSequence.Scenario.CORNER);
        int x = 0;
        for (int i = 17; i < 200; i++) {
            WheelSpeeds w = s.step(i * DT, new int[]{x,x,x}, 3.12, false, true, false);
            if (s.motion.settled) {
                assertFalse(s.done);
                assertSame(WheelSpeeds.STOP,
                        s.step((i+1) * DT, new int[]{x,x,x}, 3.12, false, false, false));
                assertTrue(s.done);
                assertEquals(0, s.index);
                return;
            }
            if (w.frontLeft > 0) x += 4;
        }
        fail("First leg never settled");
    }

    @Test
    public void earlyBrakingOutsideToleranceDoesNotStartTurn() {
        MotionSequence s = armed(MotionSequence.Scenario.CORNER);
        int x = 0;
        for (int i = 17; i < 200 && !s.done; i++) {
            WheelSpeeds w = s.step(i * DT, new int[]{x,x,x}, 3.12, false, true, false);
            if (w.frontLeft > 0) x += 9;
        }
        assertTrue(s.done && !s.motion.settled);
        assertEquals("Outside provisional tolerance", s.motion.state);
        assertEquals(0, s.index);
    }

    @Test
    public void sequenceDeadlineAndFailedLegPreventAdvance() {
        MotionSequence s = armed(MotionSequence.Scenario.SQUARE);
        s.step(30_000_000_000L, new int[3], 3.12, false, true, false);
        assertEquals("Sequence timeout", s.motion.state);
        s = armed(MotionSequence.Scenario.CORNER);
        for (int i = 17; i <= 46; i++)
            s.step(i * DT, new int[3], 3.12, false, true, false);
        assertTrue(s.done && !s.motion.settled);
        assertEquals(0, s.index);
    }

    private MotionSequence highFrictionStart() {
        MotionSequence s = armed(MotionSequence.Scenario.LEFT_90);
        double previous = 0;
        for (int i = 17; i <= 56; i++) {
            // Reproduce the small encoder and IMU response seen at the old 600 ms deadline.
            int[] ticks = i < 46 ? new int[3] : new int[]{-5, 6, -7};
            double yaw = i < 46 ? 3.12 : 3.12406;
            WheelSpeeds w = s.step(i * DT, ticks, yaw, false, true, false);
            AutoDrive.check(w);
            assertEquals(-w.frontLeft, w.frontRight, 0);
            assertTrue(w.frontRight >= previous && w.frontRight - previous <= .020001);
            previous = w.frontRight;
        }
        assertFalse(s.done);
        assertEquals(.80, previous, 1e-6);
        assertEquals("CHECKING", ((MotionPrimitive.Turn) s.motion).watchdog());
        return s;
    }

    @Test
    public void breakawayReducesPowerBrakesAndSettles() {
        MotionSequence s = highFrictionStart();
        for (int i = 1; i <= 100; i++) {
            int n = Math.min(78, i);
            int[] ticks = {-10*n, 10*n, -10*n};
            double yaw = AngleMath.normalizeRadians(3.12 + .02*n);
            WheelSpeeds w = s.step((56+i)*DT, ticks, yaw, false, true, false);
            assertEquals("RUNNING", ((MotionPrimitive.Turn) s.motion).watchdog());
            assertTrue(w.frontRight <= .55);
            if (i == 75) assertTrue(w.frontRight > 0 && w.frontRight < .30);
            if (i >= 78) assertSame(WheelSpeeds.STOP, w);
        }
        assertTrue(s.done && s.motion.settled);
    }

    @Test
    public void overshootDuringCoastAborts() {
        MotionSequence s = highFrictionStart();
        for (int i = 1; i <= 89; i++) {
            int[] ticks = {-10*i, 10*i, -10*i};
            s.step((56+i)*DT, ticks, AngleMath.normalizeRadians(3.12 + .02*i),
                    false, true, false);
        }
        assertTrue(s.done && !s.motion.settled);
        assertTrue(s.motion.state.contains("overshoot"));
    }

    @Test
    public void operatorCanAbortAtHighTorque() {
        for (boolean brake : new boolean[]{false, true}) {
            MotionSequence s = highFrictionStart();
            assertSame(WheelSpeeds.STOP, s.step(57*DT, new int[3], 3.12, false, brake, brake));
            assertEquals("Operator abort", s.motion.state);
            assertSame(WheelSpeeds.STOP, s.step(58*DT, new int[3], 3.12, false, true, false));
        }
    }

    @Test
    public void independentStartupDeadlineEvenWhenTargetCapPreventsWatchdogThreshold() {
        MotionPrimitive.Turn turn = new MotionPrimitive.Turn(.25);
        for (int i = 0; i < 16; i++) turn.step(i*DT, new int[3], 0, 0);
        for (int i = 16; i <= 91; i++) {
            WheelSpeeds w = turn.step(i*DT, new int[3], 0, 1);
            assertTrue(Math.abs(w.frontLeft) < .50);
        }
        assertTrue(turn.done);
        assertEquals("Turn startup timeout", turn.state);
    }

    @Test
    public void encoderStallAfterBreakawayStopsTurn() {
        MotionSequence s = highFrictionStart();
        for (int i = 1; i <= 21; i++) {
            int[] ticks = {-10*i, 10*i, -10};
            s.step((56+i)*DT, ticks, AngleMath.normalizeRadians(3.12 + .02*i),
                    false, true, false);
        }
        assertTrue(s.done && !s.motion.settled);
        assertEquals("Stall or reversed encoder 2", s.motion.state);
    }
}
