package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.auto.ShotLock;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

public class TeleOpFeederTest {
    private final Rig rig = new Rig();
    private double intakePower;
    private final IntakeSubsystem intake = new IntakeSubsystem(p -> intakePower = p, 1, 1, .1);
    private final ShotLock lock = new ShotLock("RED", 0, 1, 3);

    private static TargetObservation frame(int ms) {
        return new TargetObservation(true, "RED SCORING", 2, 0, 0, ms * 1000000L);
    }

    private void ready() {
        rig.sample(20, 1000);
        rig.sample(120, 1000);
        rig.sample(220, 1000);
        assertTrue(rig.shooter.gate.ready);
    }

    private void command(
            boolean request,
            boolean lb,
            ShotLock calibrated,
            TargetObservation target,
            boolean still,
            int ms,
            boolean expected) {
        boolean feeding = BaseTeleOp.commandFeeder(
                rig.shooter, request, lb, calibrated, target, still, ms * 1000000L);
        BaseTeleOp.commandIntake(intake, TeleOpProfile.COMPETITION, false, request, feeding);
        assertEquals(expected, feeding);
        assertEquals(expected ? 1 : 0, intakePower, 0);
        rig.assertFeed(expected);
    }

    @Test public void legacyDriverStationNameIsExact() {
        assertEquals("SON SON SON TELEOP", LegacyPowerTeleOp.class.getAnnotation(
                com.qualcomm.robotcore.eventloop.opmode.TeleOp.class).name());
    }

    @Test public void heldLegacyReverseCutsFeederBeforeIntakeAndReleaseRestoresTriggers() {
        rig.shooter.startLegacyTeleOp();
        rig.sample(2500, 0);
        IntakeSubsystem realPowers = new IntakeSubsystem(power -> {
            if (power < 0) rig.assertFeed(false);
            intakePower = power;
        }, Intake.INTAKE_POWER, Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);

        for (int lt : new int[]{0, 1}) {
            for (int rt : new int[]{0, 1}) {
                boolean intakeOnly = lt == 1 && rt == 0;
                boolean request = BaseTeleOp.rtOnly(lt, rt);
                assertTrue(BaseTeleOp.commandLegacy(rig.shooter, realPowers, false, true, false));
                rig.assertFeed(true);
                for (int loop = 0; loop < 3; loop++) {
                    assertFalse(BaseTeleOp.commandLegacy(rig.shooter, realPowers, intakeOnly, request, true));
                    rig.assertFeed(false);
                    assertEquals(-.25, intakePower, 0);
                    assertTrue(rig.shooter.autoStatus().contains("shooterLeft=0.95 shooterRight=0.95"));
                }
                assertEquals(request, BaseTeleOp.commandLegacy(
                        rig.shooter, realPowers, intakeOnly, request, false));
                rig.assertFeed(request);
                assertEquals(intakeOnly || request ? 1 : 0, intakePower, 0);
            }
        }
    }

    @Test public void faultedIntakeCannotRestartDuringLegacyReverse() {
        rig.shooter.startLegacyTeleOp();
        rig.sample(2500, 0);
        BaseTeleOp.commandLegacy(rig.shooter, intake, false, true, true);
        assertTrue(intakePower < 0);
        rig.shooter.stop();
        intake.stop();
        // Same inhibited channel passed by activeLoop after channelReady() fails.
        for (boolean down : new boolean[]{true, false}) {
            assertFalse(BaseTeleOp.commandLegacy(rig.shooter, null, true, true, down));
            rig.assertStopped();
            rig.assertFeed(false);
            assertEquals(0, intakePower, 0);
        }
    }

    @Test public void mainAndTestKeepExistingIntakeRules() {
        for (TeleOpProfile profile : new TeleOpProfile[]{TeleOpProfile.COMPETITION, TeleOpProfile.TEST}) {
            BaseTeleOp.commandIntake(intake, profile, true, false, false);
            assertEquals(1, intakePower, 0);
            BaseTeleOp.commandIntake(intake, profile, false, true, false);
            assertEquals(profile == TeleOpProfile.TEST ? 1 : 0, intakePower, 0);
            BaseTeleOp.commandIntake(intake, profile, false, false, false);
            assertEquals(0, intakePower, 0);
        }
    }

    @Test public void timedMainRtNeedsNoCameraAndReleaseKeepsBothShootersRunning() {
        rig.shooter.startLegacyTeleOp();
        rig.sample(2499, 0);
        command(true, false, null, TargetObservation.NONE, false, 2499, false);
        rig.sample(2500, 0);
        command(true, false, null, TargetObservation.NONE, false, 2500, true);
        rig.sample(2600, 0);
        command(false, false, null, TargetObservation.NONE, false, 2600, false);
        rig.assertSpinning();
        assertTrue(rig.shooter.autoStatus().contains("shooterLeft=0.95 shooterRight=0.95"));
        rig.shooter.stop();
        rig.assertStopped();
    }

    private void assisted(int ms, boolean expected) {
        rig.sample(ms, 1000);
        command(true, true, lock, frame(ms), true, ms, expected);
    }

    private void acquire() {
        ready();
        assisted(240, false);
        assisted(320, false);
        assisted(400, true);
    }

    @Test
    public void manualNeedsNoCameraButShaftMustSettleAndRecover() {
        rig.sample(20, 1000);
        command(true, false, null, TargetObservation.NONE, false, 20, false);
        rig.sample(120, 1000);
        rig.sample(220, 1000);
        command(true, false, null, TargetObservation.NONE, false, 220, true);
        rig.sample(240, 900);
        command(true, false, null, TargetObservation.NONE, false, 240, false);
        rig.sample(260, 1000);
        command(true, false, null, TargetObservation.NONE, false, 260, false);
        rig.sample(360, 1000);
        rig.sample(460, 1000);
        command(true, false, lock, frame(100), false, 460, true);
        rig.sample(480, 900);
        command(true, false, lock, frame(480), true, 480, false);
    }

    @Test
    public void onlyExplicitMainRtWithoutLtMayRequestFeed() {
        ready();
        assertTrue(BaseTeleOp.rtOnly(0, 1));
        for (double[] triggers :
                new double[][] {{0, 0}, {1, 0}, {1, 1}, {0, .1}, {0, Double.NaN}}) {
            boolean request = BaseTeleOp.rtOnly(triggers[0], triggers[1]);
            assertFalse(request);
            command(request, false, null, TargetObservation.NONE, true, 220, false);
        }
        command(
                TeleOpProfile.TEST.feederPower(BaseTeleOp.rtOnly(0, 1)) > 0,
                false,
                null,
                TargetObservation.NONE,
                true,
                220,
                false);
        command(true, true, null, frame(220), true, 220, false);
    }

    @Test
    public void lostStaleOrUnsettledAssistanceNeverFallsBackToManual() {
        acquire();
        command(true, true, lock, frame(400), true, 501, false);
        assisted(520, false);
        assisted(600, false);
        assisted(680, true);
        command(true, true, lock, TargetObservation.NONE, true, 690, false);
        assisted(700, false);
        assisted(780, false);
        assisted(860, true);
        command(true, true, lock, frame(870), false, 870, false);
    }

    @Test
    public void releasingRtOrChangingModeInvalidatesOldLock() {
        acquire();
        command(false, true, lock, frame(420), true, 420, false);
        assisted(440, false);
        assisted(520, false);
        assisted(600, true);
        command(true, false, lock, TargetObservation.NONE, false, 610, true);
        assisted(620, false);
    }

    @Test
    public void assistedDipAndEncoderFaultCutPhysicalOutput() {
        acquire();
        rig.sample(420, 900);
        command(true, true, lock, frame(420), true, 420, false);
        rig.sample(440, 1000);
        rig.sample(540, 1000);
        assisted(640, false);
        assisted(720, false);
        assisted(800, true);
        rig.sample(820, Double.NaN);
        command(true, false, lock, frame(820), true, 820, false);
        rig.assertStopped();
    }

    @Test
    public void stopCancelsBothModesEvenWithRtHeld() {
        acquire();
        rig.shooter.stop();
        rig.assertStopped();
        command(true, true, lock, frame(420), true, 420, false);
        command(true, false, null, TargetObservation.NONE, true, 420, false);
        rig.assertStopped();
    }
}
