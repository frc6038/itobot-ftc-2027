package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import static com.qualcomm.robotcore.hardware.DcMotor.RunMode.*;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.*;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.junit.Test;

import java.lang.reflect.Proxy;

public class ShooterSubsystemTest {
    static final class Motor {
        double speed, power, amps = 1;
        boolean failStop, failWrite, overCurrent, enabled = true, supportsCurrent = true;
        int position, reads;
        DcMotorEx.RunMode mode = RUN_WITHOUT_ENCODER;
        DcMotorEx.ZeroPowerBehavior behavior = BRAKE;

        DcMotorEx mock() {
            return (DcMotorEx)
                    Proxy.newProxyInstance(
                            getClass().getClassLoader(),
                            new Class<?>[] {DcMotorEx.class},
                            (proxy, method, args) -> {
                                switch (method.getName()) {
                                    case "getMode":
                                        return mode;
                                    case "isOverCurrent":
                                        return overCurrent;
                                    case "isMotorEnabled":
                                        return enabled;
                                    case "getCurrent":
                                        if (!supportsCurrent)
                                            throw new UnsupportedOperationException();
                                        return amps;
                                    case "getVelocity":
                                        reads++;
                                        return speed;
                                    case "getCurrentPosition":
                                        reads++;
                                        return position;
                                    case "setZeroPowerBehavior":
                                        behavior = (DcMotorEx.ZeroPowerBehavior) args[0];
                                        return null;
                                    case "getZeroPowerBehavior":
                                        return behavior;
                                    case "setPower":
                                        double command = (double) args[0];
                                        if (command == 0 ? failStop : failWrite)
                                            throw new IllegalStateException();
                                        power = command;
                                        return null;
                                    default:
                                        throw new AssertionError(method);
                                }
                            });
        }
    }

    /** Synthetic plant and gains only. Left feedback remains at zero. */
    public static final class Rig {
        final Motor l = new Motor(), r = new Motor(), f = new Motor();
        final ShaftController controller;
        int ms;
        double voltage = 12;
        public final ShooterSubsystem shooter;

        public Rig() {
            this(false, true, Double.NaN, Double.NaN);
            shooter.start();
        }

        Rig(boolean disabled, boolean validated, double leftMax, double rightMax) {
            this(disabled, validated, leftMax, rightMax, new ShaftController(1000, .006, .002, .001, .8));
        }

        public static Rig configured() {
            return new Rig(false, ShooterSubsystem.approved(), Double.NaN, Double.NaN, ShaftController.configured());
        }

        public void simulateShooterOvercurrent() { l.overCurrent = true; }

        public void assertShooterPower(double power) {
            assertEquals(power, l.power, 0);
            assertEquals(power, r.power, 0);
        }

        public void assertSpinning() {
            assertTrue(l.power > 0);
            assertEquals(l.power, r.power, 0);
            assertEquals(0, l.reads);
        }

        private Rig(boolean disabled, boolean validated, double leftMax, double rightMax, ShaftController controller) {
            this.controller = controller;
            shooter =
                    new ShooterSubsystem(
                            l.mock(),
                            r.mock(),
                            f.mock(),
                            controller,
                            () -> ms,
                            () -> voltage,
                            disabled,
                            validated,
                            leftMax,
                            rightMax);
        }

        public void sample(int millis, double speed) {
            ms = r.position = millis;
            r.speed = speed;
            shooter.update();
            assertEquals(l.power, r.power, 0);
            assertEquals(0, l.reads);
        }

        void ready() {
            for (int t = 20; t <= 600; t += 20) sample(t, 1000);
            assertTrue(shooter.gate.ready);
            assertTrue(shooter.feed(true));
        }

        public void assertFeed(boolean expected) {
            assertEquals(expected ? 1 : 0, f.power, 0);
        }

        public void assertStopped() {
            assertFeed(false);
            assertEquals(0, l.power, 0);
            assertEquals(0, r.power, 0);
            assertEquals(0, controller.integralVolts, 0);
            assertEquals(0, controller.power, 0);
            assertFalse(shooter.gate.ready);
        }
    }

    @Test
    public void singleEncoderRegulatesBothMotorsAndRecoversUnderLoad() {
        Rig rig = new Rig();
        assertEquals(.8, rig.l.power, 0);
        rig.sample(20, 1000);
        assertEquals(.5, rig.l.power, 1e-9);
        assertFalse(rig.shooter.feed(true));
        for (int t = 40; t <= 600; t += 20) rig.sample(t, 1000);
        assertTrue(rig.shooter.feed(true));
        assertEquals(.5, rig.l.power, 1e-9);
        rig.voltage = 10;
        rig.sample(620, 1000);
        assertEquals(.6, rig.r.power, 1e-9);
        rig.sample(640, 850);
        assertTrue(rig.r.power > .6);
        rig.assertFeed(false);
        assertTrue(rig.shooter.gate.recovering);
        for (int t = 660; t <= 860; t += 20) {
            rig.sample(t, 1000);
            assertEquals(t == 860, rig.shooter.feed(true));
        }
        assertEquals(0, rig.l.reads);
        assertTrue(rig.r.reads > 0);
        assertEquals(0, rig.l.position);
        rig.shooter.stop();
        rig.assertStopped();
        assertFalse(rig.shooter.feed(true));
    }

    @Test
    public void stalledStartupCannotReachFullPowerOrWindUp() {
        Rig rig = new Rig();
        for (int ms = 20; ms <= 500; ms += 20) {
            rig.ms = ms;
            rig.shooter.update();
            assertTrue(rig.r.power <= .8);
            assertEquals(rig.r.power, rig.l.power, 0);
            assertEquals(0, rig.controller.integralVolts, 0);
            assertFalse(rig.shooter.feed(true));
        }
        rig.assertStopped();
        assertFalse(rig.shooter.gate.fault.isEmpty());
    }

    @Test
    public void unconfiguredBuildPermitsOnlyUnloadedDiagnosticPower() {
        Motor left = new Motor(), right = new Motor(), feeder = new Motor();
        ShooterSubsystem s =
                new ShooterSubsystem(
                        left.mock(),
                        right.mock(),
                        feeder.mock(),
                        new ShaftController(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN),
                        () -> 0,
                        () -> 12,
                        false,
                        false,
                        Double.NaN,
                        Double.NaN);
        s.begin(ShooterSubsystem.Run.LEFT_PULSE);
        assertEquals(org.firstinspires.ftc.teamcode.config.RobotConfig.Shooter.PULSE_POWER, left.power, 0);
        assertEquals(0, right.power, 0);
        assertFalse(s.feed(true));
        s.stop();
        s.begin(ShooterSubsystem.Run.BASELINE);
        assertEquals(.95, left.power, 0);
        assertEquals(.95, right.power, 0);
        assertFalse(s.feed(true));
        s.stop();
        s.begin(ShooterSubsystem.Run.TRIAL);
        assertFalse(s.gate.fault.isEmpty());
        assertEquals(0, left.power + right.power + feeder.power, 0);
    }

    @Test
    public void rightSignalLossOrOverspeedImmediatelyCutsBothChannels() {
        for (double speed : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY, 1151}) {
            Rig rig = new Rig();
            rig.ready();
            rig.sample(620, speed);
            rig.assertStopped();
            assertFalse(rig.shooter.gate.fault.isEmpty());
            rig.shooter.start();
            assertFalse(rig.shooter.feed(true));
            rig.assertStopped();
        }
    }

    @Test
    public void frozenPositionReversalOrStaleSampleStopsLiveFeeder() {
        for (int kind = 0; kind < 3; kind++) {
            Rig rig = new Rig();
            rig.ready();
            if (kind == 2) {
                rig.ms = 750;
                assertFalse(rig.shooter.feed(true));
            } else {
                rig.ms = 620;
                rig.r.position = 600 - kind;
                rig.shooter.update();
                if (kind == 0) {
                    rig.assertFeed(false);
                    assertTrue(rig.shooter.gate.fault.isEmpty());
                    rig.ms = 640;
                    rig.shooter.update();
                }
            }
            rig.assertStopped();
            assertFalse(rig.shooter.gate.fault.isEmpty());
        }
    }

    @Test
    public void everyChannelMustRemainEnabledInPowerMode() {
        for (int i = 0; i < 3; i++) {
            for (boolean disable : new boolean[] {true, false}) {
                Rig rig = new Rig();
                rig.ready();
                Motor channel = new Motor[] {rig.l, rig.r, rig.f}[i];
                if (disable) channel.enabled = false;
                else channel.mode = RUN_USING_ENCODER;
                rig.sample(620, 1000);
                rig.assertStopped();
                assertFalse(rig.shooter.feed(true));
                assertFalse(rig.shooter.gate.fault.isEmpty());
            }
        }
    }

    @Test
    public void feedRechecksMotorStateEvenBetweenUpdates() {
        Rig rig = new Rig();
        rig.ready();
        rig.l.enabled = false;
        assertFalse(rig.shooter.feed(true));
        rig.assertStopped();
    }

    @Test
    public void noUnvalidatedOrTestProfileFallback() {
        for (boolean disabled : new boolean[] {true, false}) {
            Rig rig = new Rig(disabled, disabled, Double.NaN, Double.NaN);
            rig.shooter.start();
            rig.sample(20, 1000);
            assertFalse(rig.shooter.feed(true));
            rig.assertStopped();
        }
    }

    @Test
    public void voltageMustBePlausibleAtStartAndDuringControl() {
        for (double v : new double[] {Double.NaN, 0, 7.99, 15.01, Double.POSITIVE_INFINITY}) {
            Rig rig = new Rig();
            rig.ready();
            rig.voltage = v;
            rig.sample(620, 1000);
            rig.assertStopped();
            assertFalse(rig.shooter.gate.fault.isEmpty());
            Rig atStart = new Rig(false, true, Double.NaN, Double.NaN);
            atStart.voltage = v;
            atStart.shooter.start();
            atStart.assertStopped();
            assertFalse(atStart.shooter.gate.fault.isEmpty());
        }
    }

    @Test
    public void optionalCurrentLimitsFailClosedWhenEnabled() {
        Rig optional = new Rig();
        optional.l.supportsCurrent = false;
        optional.ready();
        assertTrue(Double.isNaN(optional.shooter.leftAmps));
        for (int channel = 0; channel < 2; channel++) {
            for (boolean missing : new boolean[] {true, false}) {
                Rig rig = new Rig(false, true, 2, 3);
                rig.shooter.start();
                rig.ready();
                Motor motor = channel == 0 ? rig.l : rig.r;
                if (missing) motor.supportsCurrent = false;
                else motor.amps = 4;
                rig.sample(620, 1000);
                rig.assertStopped();
                assertFalse(rig.shooter.gate.fault.isEmpty());
            }
        }
    }

    @Test
    public void partialPowerWriteStillZerosThePairAndLatchesFault() {
        Rig rig = new Rig();
        rig.r.failWrite = true;
        assertThrows(IllegalStateException.class, () -> rig.sample(20, 100));
        rig.assertStopped();
        assertFalse(rig.shooter.gate.fault.isEmpty());
    }

    @Test
    public void exceptionalFeederStopStillZerosBothShaftMotors() {
        Rig rig = new Rig();
        rig.ready();
        rig.f.failStop = true;
        assertThrows(IllegalStateException.class, rig.shooter::stop);
        assertEquals(0, rig.l.power, 0);
        assertEquals(0, rig.r.power, 0);
        assertFalse(rig.shooter.gate.ready);
    }

    @Test
    public void explicitLegacyModeSupportsUncalibratedShooter() {
        Rig rig = new Rig(false, false, Double.NaN, Double.NaN);
        rig.shooter.startLegacyTeleOp();

        assertEquals(.90, rig.l.power, 0);
        assertEquals(.90, rig.r.power, 0);
        assertFalse(rig.shooter.feed(true));

        rig.ms = 2499;
        assertFalse(rig.shooter.feed(true));

        rig.ms = 2500;
        assertTrue(rig.shooter.feed(true));

        assertFalse(rig.shooter.feed(false));
        rig.assertFeed(false);

        rig.shooter.stop();
        rig.assertStopped();
        assertFalse(rig.shooter.feed(true));
    }

    @Test public void legacyAutoUsesTimedNinetyPercentWithoutShaftFeedback() {
        Rig rig = new Rig(false, false, Double.NaN, Double.NaN);
        rig.shooter.startLegacyAuto();
        rig.sample(2499, Double.NaN);
        assertFalse(rig.shooter.readyToFeed());
        assertFalse(rig.shooter.feed(true));
        rig.sample(2500, Double.NaN);
        assertTrue(rig.shooter.readyToFeed());
        assertTrue(rig.shooter.feed(true));
        assertEquals(.90, rig.l.power, 0);
        assertEquals(.90, rig.r.power, 0);
        assertEquals(0, rig.r.reads);
        assertTrue(rig.shooter.autoStatus().contains("feeder=1.0"));
        rig.shooter.stop();
        rig.assertStopped();
        assertFalse(rig.shooter.readyToFeed());
    }

    @Test public void legacyOverCurrentCutsPowerAndCannotRearm() {
        for (int i = 0; i < 3; i++) {
            Rig rig = Rig.configured();
            rig.shooter.startLegacyAuto();
            rig.sample(2500, 0);
            assertTrue(rig.shooter.feed(true));
            Motor motor = new Motor[]{rig.l, rig.r, rig.f}[i];
            motor.overCurrent = true;
            rig.shooter.update();
            rig.assertStopped();
            assertTrue(rig.shooter.gate.fault.contains("overcurrent"));
            motor.overCurrent = false;
            rig.shooter.startLegacyTeleOp();
            rig.assertStopped();
        }
    }

    @Test
    public void legacyModeStopsOnHardwareFault() {
        Rig rig = new Rig(false, false, Double.NaN, Double.NaN);
        rig.shooter.startLegacyTeleOp();
        rig.ms = 2500;

        assertTrue(rig.shooter.feed(true));

        rig.r.enabled = false;
        rig.shooter.update();

        rig.assertStopped();
        assertFalse(rig.shooter.gate.fault.isEmpty());
    }

    @Test
    public void legacyCannotActivateInDisabledProfile() {
        Rig rig = new Rig(true, false, Double.NaN, Double.NaN);
        rig.shooter.startLegacyTeleOp();

        rig.assertStopped();
        assertFalse(rig.shooter.feed(true));
    }

    @Test public void bothModesSurviveRecordedOneCountRollbackAndRampIntoRegulation() {
        for (boolean auto : new boolean[]{false, true}) {
            Rig rig = Rig.configured();
            if (auto) rig.shooter.startSafeAuto();
            else rig.shooter.start();
            // AUTO 1797712154472 ended scoring at count 0, delta -1, speed -0.
            // Main logged +20 immediately before failure. Later motion is simulated.
            for (int ms = 50; ms <= 350; ms += 50) {
                rig.ms = ms;
                rig.r.position = ms == 150 ? 1 : 0;
                rig.r.speed = ms == 150 ? 20 : -0.0;
                rig.shooter.update();
                rig.assertSpinning();
                assertFalse(rig.shooter.gate.responsive);
                assertFalse(rig.shooter.feed(true));
                assertEquals(.95, rig.r.power, 1e-9);
            }
            rig.ms = 400;
            rig.r.position = 5;
            rig.r.speed = 160;
            rig.shooter.update();
            assertTrue(rig.shooter.gate.responsive);
            assertEquals(1, rig.l.power, 1e-9);
            for (int ms = 450; ms <= 800; ms += 50) rig.sample(ms, 3400);
            assertTrue(rig.shooter.feed(true));
            rig.assertSpinning();
            rig.r.position--;
            rig.ms = 820;
            rig.shooter.update();
            rig.assertStopped();
        }
    }

    @Test public void signedStartupNoiseCannotHideReversalOrDisconnectedFeedback() {
        for (int kind = 0; kind < 4; kind++) {
            Rig rig = Rig.configured();
            rig.r.speed = kind == 0 ? -20 : 0;
            rig.shooter.start();
            for (int ms = 25; ms <= 500 && rig.shooter.gate.fault.isEmpty(); ms += 25) {
                rig.ms = ms;
                if (kind == 1) rig.r.position--;
                if (kind == 2) rig.r.speed = 3400;
                if (kind == 3) rig.r.position = ms % 50 == 0 ? 0 : 1;
                rig.shooter.update();
                assertFalse(rig.shooter.feed(true));
            }
            assertTrue(rig.shooter.gate.fault.contains(kind == 1 ? "reversed" : "timeout"));
            rig.assertStopped();
        }
    }

    @Test public void main234356RepeatedNegativeVelocityAtRestThenSimulatedBreakaway() {
        for (boolean auto : new boolean[]{false, true}) {
            Rig rig = Rig.configured();
            if (auto) rig.shooter.startSafeAuto();
            else rig.shooter.start();
            // Hub ms 9567175 onward. The terminal row reused the previous
            // timestamp, so feed its raw values on the next 20 ms update.
            int[][] samples = {{62,0,0}, {133,0,20}, {199,0,20}, {269,0,20},
                    {330,1,0}, {387,0,0}, {447,0,-20}, {467,0,-20}};
            for (int[] sample : samples) {
                rig.ms = sample[0];
                rig.r.position = sample[1];
                rig.r.speed = sample[2];
                rig.shooter.update();
                assertEquals(.95, rig.r.power, 0);
                rig.assertSpinning();
                assertFalse(rig.shooter.feed(true));
                assertFalse(rig.shooter.gate.responsive);
            }
            // The physical log ends in a fault. Model forward motion only here.
            rig.ms = 487;
            rig.r.speed = 200;
            rig.r.position = 4;
            rig.shooter.update();
            assertTrue(rig.shooter.gate.responsive);
            for (int ms = 507; ms <= 807; ms += 20) rig.sample(ms, 3400);
            assertTrue(rig.shooter.feed(true));
            assertFalse(rig.shooter.feed(false));
            rig.sample(827, 3400);
            rig.assertSpinning();
            rig.assertFeed(false);
            assertTrue(rig.shooter.gate.ready);
            rig.shooter.stop();
            rig.assertStopped();
        }
    }

    @Test public void missingCountDoesNotExtendFeedbackDeadline() {
        Rig rig = new Rig();
        rig.ready();
        rig.ms = 700;
        rig.shooter.update();
        rig.assertFeed(false);
        rig.sample(750, 1000);
        rig.assertStopped();
        assertTrue(rig.shooter.gate.fault.contains("gap"));
    }

    @Test public void isolatedMissingCountDropsFeedAndRequiresFreshSpeedWindow() {
        for (int speed : new int[]{0, 1000}) {
            Rig rig = new Rig();
            rig.ready();
            rig.ms = 620;
            rig.r.speed = speed;
            rig.shooter.update();
            rig.assertFeed(false);
            assertFalse(rig.shooter.feed(true));
            assertTrue(rig.shooter.gate.fault.isEmpty());
            for (int ms = 640; ms <= 840; ms += 20) {
                rig.sample(ms, 1000);
                assertEquals(ms == 840, rig.shooter.feed(true));
            }
        }
    }

    @Test public void safeAutoStartupNeedsForwardCountAndSpeedAfterOneNearZeroSample() {
        Rig rig = Rig.configured();
        rig.shooter.startSafeAuto();
        rig.ms = 50;
        rig.r.position = -1;
        rig.r.speed = -20;
        rig.shooter.update();
        assertTrue(rig.shooter.gate.fault.isEmpty());
        assertFalse(rig.shooter.gate.responsive);
        assertFalse(rig.shooter.feed(true));
        assertEquals(.95, rig.l.power, 0);
        rig.sample(100, 200);
        assertTrue(rig.shooter.gate.responsive);
        rig.assertSpinning();
        rig.sample(120, -20);
        assertFalse(rig.shooter.gate.fault.isEmpty());
        rig.assertStopped();
    }

    @Test public void autoChecksAnotherVelocityIntervalOnLateNearRestJitter() {
        // Synthetic signed sample at the fault age. The Hub logged only the fault label.
        Rig rig = Rig.configured();
        rig.shooter.startSafeAuto();
        for (int ms = 55; ms < 220; ms += 55) {
            rig.ms = ms;
            rig.shooter.update();
        }
        rig.assertSpinning();
        rig.ms = 220;
        rig.r.position = -1;
        rig.r.speed = -20;
        rig.shooter.update();
        rig.ms = 232;
        rig.shooter.update();
        assertEquals(.95, rig.l.power, 0);
        assertEquals(.95, rig.r.power, 0);
        assertFalse(rig.shooter.feed(true));
        assertTrue(rig.shooter.autoStatus().contains("shaftTps=-20.0 shaftTicks=-1 shaftDelta=-1"));
        rig.ms = 275;
        rig.r.position = 0;
        rig.r.speed = 0;
        rig.shooter.update();
        assertFalse(rig.shooter.gate.responsive);
        rig.sample(330, 200);
        rig.assertSpinning();
        for (int ms = 350; ms < 800; ms += 20) rig.sample(ms, 3400);
        assertTrue(rig.shooter.feed(true));
        String status = rig.shooter.autoStatus();
        assertTrue(status, status.contains("shooterLeft=" + rig.l.power + " shooterRight=" + rig.r.power));
        assertTrue(status, status.contains("shaftTps=3400.0") && status.contains("feeder=1.0"));
        rig.shooter.stop();
        rig.assertStopped();
        assertTrue(rig.shooter.autoStatus().contains("feeder=0.0"));
    }

    @Test public void safeAutoRejectsReverseStallInvalidAndOverSpeed() {
        for (double speed : new double[]{-20, -200, Double.NaN, 0, 4000}) {
            Rig rig = Rig.configured();
            rig.shooter.startSafeAuto();
            for (int ms = 50; ms <= 500 && rig.shooter.gate.fault.isEmpty(); ms += 50) {
                rig.ms = ms;
                rig.r.speed = speed;
                if (speed < 0) rig.r.position--;
                rig.shooter.update();
                assertFalse(rig.shooter.feed(true));
            }
            assertFalse(rig.shooter.gate.fault.isEmpty());
            rig.assertStopped();
        }
    }
}
