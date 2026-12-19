package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.junit.Test;

public class FinalTrimTest {
    private static final long MS = 1_000_000L;
    private static final int[] ENTRY = {-976, 1048, -405};
    private static final int[] END = {-982, 1055, -410};
    private final MotionPrimitive.Turn turn = new MotionPrimitive.Turn(Math.PI / 2);
    private long entry;

    private void enterTrim() {
        // Synthetic approach followed by the measured Cross residual after settling.
        for (int i = 0; i < 140; i++) {
            double fraction = Math.max(0, Math.min(1, (i - 16) / 77.0));
            int[] ticks = new int[3];
            for (int j = 0; j < 3; j++) ticks[j] = (int) Math.round(ENTRY[j] * fraction);
            entry = i * 20 * MS;
            turn.step(entry, ticks, i <= 93 ? fraction * 1.54 : 1.51662, i < 16 ? 0 : 1);
            if ("Final trim".equals(turn.state)) return;
        }
        fail(turn.state);
    }

    private WheelSpeeds sample(long ms, int[] ticks, double angle) {
        return turn.step(entry + ms * MS, ticks, angle, 1);
    }

    @Test
    public void recordedCrossTrimStopsOnFirstInBandSampleThenSettles() {
        enterTrim();
        assertEquals(.05418, turn.angle - turn.turn, .000005);
        // Logged angles and counts from 184754. Hold the previous sample between log lines.
        sample(55, ENTRY, 1.51662);
        sample(109, ENTRY, 1.51670);
        sample(165, ENTRY, 1.51670);
        int[] before = {-977, 1050, -407};
        sample(225, before, 1.51778);
        assertTrue(sample(280, before, 1.51778).frontRight > 0);
        WheelSpeeds first = sample(341, new int[]{-979, 1052, -408}, 1.52111);
        assertSame(WheelSpeeds.STOP, sample(415, END, 1.52489));
        assertEquals(.04591, turn.angle - turn.turn, .000005);
        assertEquals("Settling after trim", turn.state);
        assertSame(WheelSpeeds.STOP, first);
        for (int ms = 465; ms < 665; ms += 50) {
            assertSame(WheelSpeeds.STOP, sample(ms, END, 1.52489));
            assertFalse(turn.done);
        }
        assertSame(WheelSpeeds.STOP, sample(665, END, 1.52489));
        assertTrue(turn.done && turn.settled);
    }

    @Test
    public void firstInBandAtWatchdogDeadlineWinsEvenWithFewTicks() {
        enterTrim();
        for (int ms = 50; ms < 400; ms += 50) sample(ms, ENTRY, 1.51662);
        assertSame(WheelSpeeds.STOP, sample(400, ENTRY, 1.52489));
        assertEquals("Settling after trim", turn.state);
        assertFalse(turn.done);
    }

    @Test
    public void noImuProgressOutsideToleranceStillFails() {
        enterTrim();
        for (int ms = 50; ms <= 400; ms += 50) sample(ms, END, 1.51662);
        assertEquals("No IMU trim response", turn.state);
        assertTrue(turn.done && !turn.settled);
    }

    @Test
    public void driftingOutsideToleranceCannotRearmTrim() {
        enterTrim();
        assertSame(WheelSpeeds.STOP, sample(50, END, 1.52489));
        for (int ms = 100; ms <= 450; ms += 50)
            assertSame(WheelSpeeds.STOP, sample(ms, END, 1.51662));
        assertEquals("Outside provisional tolerance", turn.state);
        assertTrue(turn.done && !turn.settled);
    }

    @Test
    public void releaseDuringTrimOverridesAcceptance() {
        enterTrim();
        assertTrue(sample(50, ENTRY, 1.51662).frontRight > 0);
        assertSame(WheelSpeeds.STOP, turn.step(entry + 100 * MS, END, 1.52489, 0));
        assertEquals("Operator abort", turn.state);
        assertTrue(turn.done && !turn.settled);
    }
}
