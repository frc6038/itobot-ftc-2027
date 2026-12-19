package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.*;

import static org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem.Run.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.junit.Test;

public class ShooterTuningTest {
    private final Rig rig = new Rig(false, false, Double.NaN, Double.NaN);
    private final ShooterTuning.Session session = new ShooterTuning.Session(rig.shooter);

    private void tick(int elapsed, char button) {
        rig.ms += elapsed;
        boolean armed = button != '-';
        session.tick(armed, armed, button == 'X', button == 'A', button == 'Y', button == 'B');
        assertEquals(0, rig.l.reads);
        rig.assertFeed(false);
    }

    private void releaseAndRest() {
        rig.r.speed = 0;
        tick(20, '-');
        tick(200, '-');
        assertTrue(session.armed);
    }

    private void pulse(boolean left) {
        releaseAndRest();
        tick(20, 'X');
        assertEquals(left ? LEFT_PULSE : RIGHT_PULSE, session.run);
        assertEquals(left ? org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.PULSE_POWER : 0, rig.l.power, 0);
        assertEquals(left ? 0 : org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.PULSE_POWER, rig.r.power, 0);
        assertEquals(left ? BRAKE : FLOAT, rig.l.behavior);
        assertEquals(left ? FLOAT : BRAKE, rig.r.behavior);
        for (int i = 1; i <= 10; i++) {
            rig.r.position += 10;
            rig.r.speed = 200;
            tick(50, 'X');
            assertFalse(rig.shooter.feed(true));
        }
        assertEquals(OFF, session.run);
        assertEquals(left ? 1 : 2, session.passed);
        assertEquals(BRAKE, rig.l.behavior);
        assertEquals(BRAKE, rig.r.behavior);
        rig.assertStopped();
    }

    @Test
    public void pulsesObserveRightShaftOnlyRequireReleaseAndRejectCoastingStart() {
        tick(0, 'X');
        rig.assertStopped();
        pulse(true);
        tick(100, 'X');
        rig.assertStopped();
        tick(50, '-');
        rig.r.position += 10;
        tick(250, '-');
        tick(50, 'X');
        assertEquals(OFF, session.run);
        rig.assertStopped();
        pulse(false);
    }

    @Test
    public void neitherHighPowerNorTrialAllowedBeforeBothContributions() {
        releaseAndRest();
        tick(20, 'A');
        rig.assertStopped();
        pulse(true);
        releaseAndRest();
        tick(20, 'Y');
        rig.assertStopped();
        releaseAndRest();
        tick(20, 'X');
        rig.r.speed = -100;
        rig.r.position -= 10;
        tick(20, 'X');
        assertFalse(rig.shooter.gate.fault.isEmpty());
        assertEquals(BRAKE, rig.l.behavior);
        rig.assertStopped();
    }

    @Test
    public void negativeFinalDisplacementInvalidatesAnInitiallyPositivePulse() {
        releaseAndRest();
        tick(20, 'X');
        for (int i = 0; i < 9; i++) {
            rig.r.position += 10;
            rig.r.speed = 200;
            tick(50, 'X');
        }
        rig.r.position = -1;
        tick(50, 'X');
        assertEquals(0, session.passed);
        rig.assertStopped();
    }

    @Test
    public void absentRightFeedbackCannotPassTorqueTest() {
        releaseAndRest();
        tick(20, 'X');
        for (int i = 0; i < 10; i++) tick(50, 'X');
        assertEquals(0, session.passed);
        assertEquals(BRAKE, rig.r.behavior);
        rig.assertStopped();
    }

    @Test
    public void releaseCancelOrConflictingButtonsStopAndRestoreBrake() {
        releaseAndRest();
        tick(20, 'X');
        tick(20, '-');
        rig.assertStopped();
        assertEquals(BRAKE, rig.r.behavior);
        releaseAndRest();
        tick(20, 'X');
        tick(20, 'B');
        rig.assertStopped();
        assertEquals(BRAKE, rig.r.behavior);
        releaseAndRest();
        tick(20, 'X');
        session.tick(true, true, true, true, false, false);
        rig.assertStopped();
        assertEquals(BRAKE, rig.r.behavior);
        assertEquals(0, session.passed);
    }

    @Test
    public void openBaselineRecordsStableDutyVoltageSpeedAndIndividualCurrent() {
        pulse(true);
        pulse(false);
        releaseAndRest();
        rig.l.amps = 2;
        rig.r.amps = 3;
        tick(20, 'A');
        assertEquals(BASELINE, session.run);
        assertEquals(.95, rig.r.power, 0);
        assertEquals(rig.l.power, rig.r.power, 0);
        for (int i = 0; i < 61; i++) {
            rig.voltage = i < 29 ? 12 : 11;
            rig.r.position += 50;
            rig.r.speed = i == 0 ? 1100 : i % 2 == 0 ? 1001 : 999;
            tick(50, 'A');
            assertFalse(rig.shooter.feed(true));
        }
        tick(10, '-');
        rig.assertStopped();
        ShooterTuning.Window w = session.window;
        assertTrue(w.complete);
        assertEquals(1100, rig.shooter.gate.peak, 0);
        assertEquals(1000, w.mean, .1);
        assertEquals(2, w.high - w.low, 0);
        assertEquals(11, session.minV, 0);
        assertEquals(2, w.left / w.count, 0);
        assertEquals(3, w.right / w.count, 0);
        assertEquals(.95 * 11 / w.mean, w.candidate, 1e-12);
        rig.shooter.start();
        rig.assertStopped();
        assertFalse(rig.shooter.gate.fault.isEmpty());
    }

    @Test
    public void trialRunsTheSamePiWithUnvalidatedSettingsAndCannotFeed() {
        pulse(true);
        pulse(false);
        releaseAndRest();
        tick(20, 'Y');
        for (int t = 50; t < 10000; t += 50) {
            rig.r.speed = 1000;
            rig.r.position += 50;
            tick(50, 'Y');
            assertEquals(TRIAL, session.run);
            assertEquals(rig.l.power, rig.r.power, 0);
            assertFalse(rig.shooter.feed(true));
            if (t >= 500) {
                assertTrue(rig.shooter.gate.ready);
                assertEquals(.5, rig.r.power, 1e-9);
            }
        }
        tick(50, 'Y');
        assertEquals(OFF, session.run);
        rig.assertStopped();
        assertTrue(session.window.complete);
        assertTrue(Double.isNaN(session.window.candidate));
        tick(50, 'Y');
        rig.assertStopped();
    }

    @Test
    public void unstableOrDuplicateSamplesCannotCreateFeedforward() {
        ShooterTuning.Window w = new ShooterTuning.Window();
        for (int t = 0; t <= 3000; t += 50) {
            w.record(t, t % 100 == 0 ? 1000 : 1200, 12, 1, 1, true);
            w.record(t, 1000, 12, 1, 1, true);
        }
        assertFalse(w.complete);
        assertTrue(Double.isNaN(w.candidate));
    }
}
