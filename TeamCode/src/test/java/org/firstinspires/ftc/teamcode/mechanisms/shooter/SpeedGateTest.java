package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static org.junit.Assert.*;

import org.junit.Test;

public class SpeedGateTest {
    private final SpeedGate gate = new SpeedGate(1000);

    @Test
    public void rightOnlyReadinessHysteresisAndRecovery() {
        gate.start(0, 0, true);
        gate.sample(20, 970, 20);
        gate.sample(120, 1030, 120);
        gate.sample(219, 1000, 219);
        assertFalse(gate.ready);
        gate.sample(220, 1000, 220);
        assertTrue(gate.permit(true, 220));
        assertFalse(gate.permit(false, 220));
        gate.sample(240, 950, 240);
        assertTrue(gate.ready);
        gate.sample(260, 949, 260);
        assertFalse(gate.ready);
        assertTrue(gate.recovering);
        gate.sample(280, 960, 280);
        gate.sample(300, 1000, 300);
        gate.sample(400, 1000, 400);
        gate.sample(500, 1000, 500);
        assertTrue(gate.permit(true, 500));
        assertEquals(240, gate.recoveryMs);
        assertFalse(gate.permit(true, 650));
        gate.stop();
        assertFalse(gate.permit(true, 500));
    }

    @Test
    public void noStartupMovementTimesOutEvenWithVelocityReadback() {
        for (double speed : new double[] {0, 1000}) {
            SpeedGate g = new SpeedGate(1000);
            g.start(0, 0, true);
            for (int t = 100; t <= 500; t += 100) g.sample(t, speed, 0);
            assertFalse(g.fault.isEmpty());
            assertFalse(g.permit(true, 500));
        }
    }

    @Test
    public void lateFirstMotionCannotReviveAStalledStartup() {
        gate.start(0, 0, true);
        for (int t = 100; t <= 400; t += 100) gate.sample(t, 0, 0);
        gate.sample(510, 1000, 100);
        assertFalse(gate.fault.isEmpty());
        assertFalse(gate.responsive);
    }

    @Test
    public void persistentTrackingErrorAndFeedbackGapLatchOff() {
        gate.start(0, 0, true);
        for (int t = 100; t <= 4000; t += 100) gate.sample(t, 800, t);
        assertTrue(gate.fault.contains("Tracking"));
        gate.start(5000, 0, true);
        gate.sample(5100, 1000, 100);
        assertFalse(gate.responsive);
        for (int t : new int[] {0, 1, 151}) {
            SpeedGate g = new SpeedGate(1000);
            g.start(1, 0, true);
            g.sample(t, 1000, 100);
            assertFalse(g.fault.isEmpty());
        }
    }

    @Test
    public void positiveRolloverIsMovementAndOpenLoopCannotFeed() {
        gate.start(0, Integer.MAX_VALUE, false);
        gate.sample(20, 1200, Integer.MIN_VALUE);
        assertTrue(gate.responsive);
        for (int t = 40; t <= 600; t += 20) gate.sample(t, 1000, Integer.MIN_VALUE + t);
        assertFalse(gate.permit(true, 600));
        assertFalse(gate.ready);
    }

    @Test
    public void unmeasuredCountsCannotProduceRpm() {
        assertTrue(Double.isNaN(SpeedGate.flywheelRpm(1000, Double.NaN)));
        assertTrue(Double.isNaN(SpeedGate.flywheelRpm(1000, 0)));
        assertEquals(600, SpeedGate.flywheelRpm(1000, 100), 0);
    }

    @Test
    public void badTargetsAndUnmeasuredGainsCannotStart() {
        for (double v : new double[] {0, .1, -1, 32768, Double.NaN, Double.POSITIVE_INFINITY}) {
            SpeedGate g = new SpeedGate(v);
            g.start(0, 0, true);
            assertFalse(g.fault.isEmpty());
        }
        assertFalse(new ShaftController(1000, Double.NaN, 1, 1, 1).valid(true));
        assertFalse(new ShaftController(1000, 1, Double.NaN, 1, 1).valid(true));
        assertFalse(new ShaftController(1000, 1, 1, Double.NaN, 1).valid(false));
        assertFalse(new ShaftController(1000, 1, 1, 1, 1.01).valid(true));
        assertFalse(new ShaftController(1000, 1, 1, 0, 1).valid(true));
        assertTrue(new ShaftController(1000, 1, 1, 0, 1).valid(false));
    }

    @Test
    public void saturationBothWaysDoesNotWindUpAndResetClearsAllState() {
        ShaftController controller = new ShaftController(1000, .006, .1, .05, .7);
        for (int i = 0; i < 100; i++) controller.step(20, 0, 12, true);
        assertEquals(.7, controller.power, 1e-9);
        assertEquals(0, controller.integralVolts, 0);
        assertEquals(.5, controller.step(20, 1000, 12, true), 1e-9);
        for (int i = 0; i < 100; i++) controller.step(20, 1100, 12, true);
        assertEquals(0, controller.power, 0);
        assertEquals(0, controller.integralVolts, 0);
        controller.step(100, 990, 12, true);
        assertEquals(.025, controller.integralVolts, 1e-9);
        controller.reset();
        assertEquals(
                0,
                controller.power
                        + controller.integralVolts
                        + controller.correction
                        + controller.feedforward,
                0);
        assertEquals(.7 * .1, controller.step(120, 1000, 12, true), 1e-9);
        assertThrows(IllegalArgumentException.class, () -> controller.step(0, 1000, 12, true));
        assertThrows(IllegalArgumentException.class, () -> controller.step(150, 1000, 12, true));
    }

    @Test
    public void closedLoopTracksSyntheticShaftThroughVoltageAndLoadSteps() {
        ShaftController controller = new ShaftController(1000, .006, .003, .02, .9);
        double speed = 0;
        for (int i = 0; i < 500; i++) {
            double v = i < 100 ? 12 : 10;
            double load = i >= 200 && i < 350 ? 1 : 0;
            double command = controller.step(20, speed, v, true);
            assertTrue(command >= 0 && command <= .9);
            speed += .1 * ((command * v - load) / .006 - speed);
            if (i == 99 || i == 199 || i == 349 || i == 499) assertEquals(1000, speed, 4);
        }
    }
}
