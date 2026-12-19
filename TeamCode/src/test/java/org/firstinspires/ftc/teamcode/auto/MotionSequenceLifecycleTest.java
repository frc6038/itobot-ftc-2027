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
                assertTrue(Math.max(Math.abs(w.frontLeft), Math.abs(w.frontRight)) <= .30);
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
        assertTrue(w.frontLeft < 0 && w.frontRight <= .030001);
        for (int i = 18; i <= 46; i++)
            s.step(i * DT, new int[3], 3.12, false, true, false);
        assertTrue(s.done && !s.motion.settled);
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
}
