package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.junit.Assert.*;

import org.junit.Test;

public class SpeedGateTest {
    private final SpeedGate gate = new SpeedGate(1000, 1200);

    private void sample(int ms, double l, double r) {
        gate.sample(ms, l, r, ms, ms);
    }

    @Test
    public void motorGearAndWheelUnits() {
        assertEquals(1000, SpeedGate.ticksPerSecond(600, 20, 10, .5), 0);
        assertEquals(200, SpeedGate.ticksPerSecond(600, 20, 1, 1), 0);
    }

    @Test
    public void twoIndependentTargetsSettleLoseRecoverAndStop() {
        gate.start(0, 0, 0);
        sample(1, 1000, 1000);
        sample(201, 1000, 1000);
        assertFalse(gate.ready);
        sample(210, 1000, 1200);
        sample(409, 1000, 1200);
        assertFalse(gate.permit(true));
        sample(410, 1000, 1200);
        assertTrue(gate.permit(true));
        assertFalse(gate.permit(false));
        sample(420, 960, 1200);
        assertTrue(gate.ready);
        sample(430, 940, 1200);
        assertTrue(gate.recovering);
        assertFalse(gate.permit(true));
        sample(450, 1000, 1200);
        sample(649, 1000, 1200);
        assertFalse(gate.ready);
        sample(650, 1000, 1200);
        assertTrue(gate.ready);
        gate.stop();
        sample(900, 1000, 1200);
        assertFalse(gate.permit(true));
    }

    @Test
    public void missingFeedbackCannotBeMaskedByVelocity() {
        gate.start(0, 0, 0);
        gate.sample(250, 1000, 1200, 250, 0);
        gate.sample(500, 1000, 1200, 500, 0);
        assertFalse(gate.ready);
        assertTrue(gate.fault.contains("response"));
    }

    @Test
    public void invalidReverseOverAndUnconfiguredLatch() {
        for (double v : new double[] {Double.NaN, -1, Double.POSITIVE_INFINITY, 1200}) {
            SpeedGate s = new SpeedGate(1000, 1200);
            s.start(0, 0, 0);
            s.sample(1, v, 1200, 1, 1);
            assertFalse(s.fault.isEmpty());
            assertFalse(s.permit(true));
        }
        SpeedGate s = new SpeedGate(0, 1200);
        s.start(0, 0, 0);
        assertFalse(s.fault.isEmpty());
    }

    @Test
    public void unreachableTarget() {
        gate.start(0, 0, 0);
        for (int ms = 100; ms <= 4100; ms += 100) sample(ms, 1000, 900);
        assertTrue(gate.fault.contains("Tracking"));
    }

    @Test
    public void feedbackGapAndPositionReversalCutAnAlreadyReadyFeeder() {
        for (boolean reversed : new boolean[] {false, true}) {
            SpeedGate s = new SpeedGate(1000, 1200);
            s.start(0, 0, 0);
            s.sample(20, 1000, 1200, 20, 24);
            s.sample(220, 1000, 1200, 220, 264);
            assertTrue(s.permit(true));
            s.sample(reversed ? 240 : 720, 1000, 1200, 240, reversed ? 263 : 864);
            assertFalse(s.permit(true));
            assertFalse(s.fault.isEmpty());
            s.start(1000, 0, 0);
            assertFalse(s.permit(true));
        }
    }

    @Test
    public void unknownGearingCannotReportFabricatedRpm() {
        assertTrue(Double.isNaN(SpeedGate.flywheelRpm(1000, Double.NaN)));
        assertEquals(600, SpeedGate.flywheelRpm(1000, 100), 1e-9);
        for (double t : new double[] {0, .49, -1, Double.NaN, 32768})
            assertFalse(SpeedGate.validTarget(t));
    }

    @Test
    public void tuningPulsesRejectCrossedOrMissingChannels() {
        assertTrue(ShooterTuning.pulsePassed(0, 20, 0, 30, 0));
        assertTrue(ShooterTuning.pulsePassed(1, 0, 20, 0, 30));
        assertFalse(ShooterTuning.pulsePassed(1, 20, 0, 30, 0));
        assertFalse(ShooterTuning.pulsePassed(0, 20, 20, 30, 30));
        assertFalse(ShooterTuning.pulsePassed(1, 0, 0, 0, 30));
    }
}
