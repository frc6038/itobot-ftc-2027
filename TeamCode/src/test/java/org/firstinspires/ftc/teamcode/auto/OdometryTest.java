package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.*;
import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.junit.Test;

public class OdometryTest {
    static Calibration fixture() {
        Calibration c = new Calibration();
        c.forwardMetersPerTick = .001;
        c.trackMeters = .4;
        c.maxTicksPerSecond = 10000;
        c.forwardMps = .6;
        c.reverseMps = .5;
        c.turnRate = 1.5;
        c.maxYawRate = 20;
        c.accel = .8;
        c.decel = .7;
        c.lookaheadMeters = .18;
        c.abortMeters = .3;
        c.maxPairMps = .2;
        c.maxYawResidual = .3;
        c.stallPower = .06;
        c.encodersVerified = c.pathTestApproved = true;
        return c;
    }

    private final Calibration c = fixture();

    private EncoderPose origin() {
        return new EncoderPose(Pose2d.ORIGIN, c);
    }

    @Test
    public void pairedWheelsAndHardRejection() {
        for (double f : new double[] {-2, -.4, 0, 1})
            for (double r : new double[] {-1, 0, .8}) {
                WheelSpeeds w = AutoDrive.mix(f, r);
                AutoDrive.check(w);
                double k = Math.max(1, Math.abs(f) + Math.abs(r));
                assertEquals((f + r) / k, w.frontLeft, 1e-9);
                assertEquals((f - r) / k, w.frontRight, 1e-9);
            }
        for (WheelSpeeds w :
                new WheelSpeeds[] {
                    new WheelSpeeds(1, -1, -1, 1),
                    new WheelSpeeds(2, 0, 2, 0),
                    new WheelSpeeds(Double.NaN, 0, Double.NaN, 0)
                }) assertThrows(IllegalArgumentException.class, () -> AutoDrive.check(w));
        assertTrue(DriveEncoderDiagnostic.classify(1, false).contains("insufficient"));
        assertTrue(DriveEncoderDiagnostic.classify(-1, false).contains("insufficient"));
    }

    @Test
    public void threeEncoderSnapshotSurvivesFirstAndRepeatedLoops() {
        int[] ticks = {11, -22, 33};
        int[] prior = ticks.clone();
        OdometryCalibration.updatePrior(ticks, prior);
        for (int i = 0; i < 10; i++) {
            ticks[0]++;
            ticks[1]--;
            ticks[2] += 2;
            assertEquals(2, ticks[2] - prior[2]);
            OdometryCalibration.updatePrior(ticks, prior);
            assertArrayEquals(ticks, prior);
        }
        assertThrows(IllegalArgumentException.class,
                () -> OdometryCalibration.updatePrior(new int[4], new int[4]));
        assertThrows(IllegalArgumentException.class,
                () -> OdometryCalibration.updatePrior(ticks, new int[2]));
    }

    @Test
    public void rawCalibrationChecksRequiredDirectionsOnly() {
        for (int i = 0; i < 3; i++) {
            for (int sign : new int[] {-1, 1}) {
                assertEquals("", OdometryCalibration.rawFault(0, 10 * sign, i, sign * .2));
                assertTrue(OdometryCalibration.rawFault(0, 1, i, sign).contains("insufficient"));
                assertTrue(OdometryCalibration.rawFault(0, -10 * sign, i, sign).contains("reversed"));
            }
        }
    }

    @Test
    public void limitRequiresStationaryNeutralAndFreshPress() {
        OdometryCalibration.Controls t = new OdometryCalibration.Controls();
        t.update(0, 0, false, false, 1);
        t.update(0, 0, false, true, 1);
        assertEquals(.3, t.limit(), 0);
        t.update(0, 0, false, true, 0);
        t.update(0, 0, false, true, -1);
        assertEquals(.2, t.limit(), 0);
        for (double limit : new double[] {.3, .4, .6, .8, 1, 1}) {
            t.update(0, 0, false, true, 0);
            t.update(0, 0, false, true, 1);
            assertEquals(limit, t.limit(), 0);
        }
    }

    @Test
    public void continuousDriveBeyondOneMinuteRequiresInitialNeutralAndHonorsBrake() {
        OdometryCalibration.Controls t = new OdometryCalibration.Controls();
        assertSame(WheelSpeeds.STOP, t.update(1, 0, false, true, 0));
        WheelSpeeds prior = t.update(0, 0, false, true, 0);
        for (int i = 0; i <= 610; i++) {
            WheelSpeeds next = t.update(1, .2, false, false, 0);
            prior = t.checkMotion(i * 100_000_000L, new int[]{3*i, 2*i, 3*i}, prior, next);
            AutoDrive.check(prior);
            assertEquals(.3, prior.frontLeft, 1e-9);
            assertEquals(.2, prior.frontRight, 1e-9);
        }
        assertSame(WheelSpeeds.STOP, t.update(1, 0, true, false, 0));
        assertSame(WheelSpeeds.STOP, t.update(0, 0, true, true, 0));
        assertSame(WheelSpeeds.STOP, t.update(1, 0, false, true, 0));
        t.update(0, 0, false, true, 0);
        assertEquals(-.3, t.update(-1, 0, false, true, 0).frontLeft, 0);
    }

    @Test
    public void weakResponseWarnsThenInhibitsUntilNeutral() {
        OdometryCalibration.Controls t = new OdometryCalibration.Controls();
        int[] ticks = new int[3];
        t.update(0, 0, false, true, -1);
        WheelSpeeds w = t.update(1, 0, false, true, 0);
        t.checkMotion(0, ticks, WheelSpeeds.STOP, w);
        assertSame(w, t.checkMotion(400000000L, ticks, w, w));
        assertTrue(t.warning.contains("FL insufficient"));
        assertSame(WheelSpeeds.STOP, t.checkMotion(800000000L, ticks, w, w));
        assertSame(WheelSpeeds.STOP, t.update(-1, 0, false, false, 0));
        t.update(0, 0, false, true, 0);
        WheelSpeeds reverse = t.update(-1, 0, false, true, 0);
        assertEquals(-.2, reverse.frontLeft, 0);
        t.checkMotion(900000000L, ticks, WheelSpeeds.STOP, reverse);
        ticks[0] = 10;
        assertSame(WheelSpeeds.STOP, t.checkMotion(1300000000L, ticks, reverse, reverse));
        assertTrue(t.inhibit.contains("FL reversed"));
    }

    @Test
    public void arcMatchesIndependentCircleAndOffset() {
        EncoderPose p = origin();
        p.sample(0, new int[3], 2.8);
        p.sample(200000000, new int[] {200, 600, 200}, 3.8 - 2 * Math.PI);
        assertTrue(p.valid);
        assertEquals(.4 * Math.sin(1), p.getPose().xMeters, 1e-10);
        assertEquals(.4 * (1 - Math.cos(1)), p.getPose().yMeters, 1e-10);
        assertEquals(5, p.omega, 1e-8);
        assertEquals(0, p.yawResidual, 1e-8);
        assertEquals(p.getPose().xMeters / .2, p.vx, 1e-8);
        assertEquals(1, EncoderPose.sinc(1e-10), 1e-15);
    }

    @Test
    public void pureTurnForwardReverseRollover() {
        EncoderPose p = origin();
        int z = Integer.MAX_VALUE - 10;
        p.sample(0, new int[] {z, z, z}, 0);
        p.sample(100000000, new int[] {z + 100, z + 100, z + 100}, 1e-12);
        assertEquals(.1, p.getPose().xMeters, 1e-10);
        p.sample(200000000, new int[] {z, z, z}, 0);
        p.sample(300000000, new int[] {z - 100, z + 100, z - 100}, .5);
        assertTrue(p.valid);
        assertEquals(0, p.getPose().xMeters, 1e-10);
        assertEquals(.5, p.getPose().headingRadians, 1e-10);
        assertThrows(UnsupportedOperationException.class, () -> p.setPose(Pose2d.ORIGIN));
    }

    @Test
    public void rrCannotAffectHealthOrPoseEvenWithDemand() {
        EncoderPose p = origin();
        c.layout = Calibration.Layout.FOUR_WHEEL_IMU;
        for (int i = 0; i < 12; i++)
            p.sample(
                    i * 100000000L,
                    new int[] {10 * i, 12 * i, 14 * i, i % 2 == 0 ? Integer.MIN_VALUE : 0},
                    0,
                    AutoDrive.mix(.2, 0));
        assertTrue(p.valid);
        assertEquals(.132, p.getPose().xMeters, 1e-8);
        EncoderPose four = origin();
        four.sample(0, new int[4], 0);
        four.sample(100000000, new int[] {10, 8, 10, 12}, 0);
        assertEquals(.01, four.getPose().xMeters, 1e-10);
        four.sample(200000000, new int[3], 0);
        assertFalse(four.valid);
    }

    @Test
    public void faultLatchAndIntervals() {
        for (double angle : new double[] {Double.NaN, Double.POSITIVE_INFINITY, 2}) {
            EncoderPose p = origin();
            p.sample(0, new int[3], 0);
            p.sample(100000000, new int[3], angle);
            assertFalse(p.valid);
        }
        for (long ns : new long[] {-1, 0, 500000001}) {
            EncoderPose p = origin();
            p.sample(0, new int[3], 0);
            p.sample(ns, new int[3], 0);
            p.sample(100000000, new int[3], 0);
            assertFalse(p.valid);
        }
        EncoderPose p = origin();
        p.sample(0, new int[3], 0);
        p.sample(1000000, new int[] {13, 0, 0}, 0);
        assertFalse(p.valid);
    }

    @Test
    public void residualsAndStallRespectStationaryWheels() {
        for (int k = 0; k < 4; k++) {
            EncoderPose p = origin();
            for (int i = 0; i < 10; i++) {
                int x = 10 * i;
                int[] ticks =
                        k == 0
                                ? new int[] {x, 0, x}
                                : k == 1
                                        ? new int[] {x * 4, x, x}
                                        : k == 2 ? new int[] {x, 3 * x, x} : new int[] {x, x, x};
                p.sample(
                        i * 100000000L,
                        ticks,
                        k == 0 ? -.025 * i : 0,
                        k == 0 ? AutoDrive.mix(.1, .1) : WheelSpeeds.STOP);
            }
            if (k == 0 || k == 3) assertTrue(p.valid);
            else assertTrue(p.fault.contains("disagreement"));
            if (k == 3) assertTrue(p.unexpected);
        }
    }
}
