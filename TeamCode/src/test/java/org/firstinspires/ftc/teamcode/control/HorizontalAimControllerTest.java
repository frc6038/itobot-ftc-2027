package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

import static org.junit.Assert.*;

public class HorizontalAimControllerTest {
    private final HorizontalAimController aim = new HorizontalAimController(0.8, 0.04, 0.25, 0.02, 0, 100);

    @Test
    public void bearingTurnsBothWaysAndLimitsLargeErrors() {
        assertEquals(-0.04, aim.calculate(target(0.03, 1000), 1050), 1e-9);
        assertEquals(-0.08, aim.calculate(target(0.1, 1000), 1050), 1e-9);
        assertEquals(0.08, aim.calculate(target(-0.1, 1000), 1050), 1e-9);
        assertEquals(-0.25, aim.calculate(target(1, 1000), 1050), 1e-9);
    }

    @Test
    public void staleLostFutureAndInvalidFramesCannotCommandTurn() {
        assertEquals(0, aim.calculate(target(0.4, 1000), 1101), 0);
        assertEquals(0, aim.calculate(target(0.4, 1100), 1050), 0);
        assertEquals(0, aim.calculate(TargetObservation.NONE, 1050), 0);
        assertEquals(0, aim.calculate(null, 1050), 0);
        assertEquals(0, aim.calculate(target(Double.NaN, 1000), 1050), 0);
        assertFalse(aim.isAligned(TargetObservation.NONE, 1050));
    }

    @Test
    public void toleranceStopsHuntingAndOffsetMovesAimPoint() {
        assertTrue(aim.isAligned(target(0.01, 1000), 1050));
        assertEquals(0, aim.calculate(target(0.01, 1000), 1050), 0);
        HorizontalAimController offset = new HorizontalAimController(0.8, 0.04, 0.25, 0.02, 0.1, 100);
        assertTrue(offset.isAligned(target(0.1, 1000), 1050));
        assertEquals(0.08, offset.calculate(target(0, 1000), 1050), 1e-9);
    }

    private static TargetObservation target(double bearing, long timestamp) {
        return new TargetObservation(true, "RED AUDIENCE", 2, bearing, 0, timestamp);
    }
}
