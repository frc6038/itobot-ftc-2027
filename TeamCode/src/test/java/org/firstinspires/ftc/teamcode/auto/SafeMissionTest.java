package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.SafeMission.*;
import static org.firstinspires.ftc.teamcode.auto.SafeMission.Stage.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.config.RobotConfig.Intake;
import org.junit.Test;

public class SafeMissionTest {
    static Approval fixture() {
        Approval a = new Approval();
        a.accepted = true;
        a.count = 4;
        a.minRange = .95;
        a.maxRange = 1.05;
        java.util.Arrays.fill(a.durations, 120);
        java.util.Arrays.fill(a.gaps, 160);
        a.gaps[0] = 0;
        a.parkMs = 17000;
        return a;
    }

    @Test public void geometryAndAllDepartureChoices() {
        double total = 0;
        double[] lengths = {0, .541468, .732417, 1.523306};
        for (int i = 1; i <= 3; i++) {
            double len = new PedroBridge(line(i)).length;
            assertEquals(lengths[i], len, .0000005);
            total += len;
        }
        assertEquals(2.797190, total, .0000005);
        assertEquals(-89.4387, Math.toDegrees(REAR), 1e-8);
        double forward = rotation(REAR, false, false);
        assertEquals(159.3805, Math.toDegrees(forward), 1e-6);
        assertTrue(forward < rotation(REAR, true, false));
        assertTrue(forward < rotation(REAR, false, true));
        assertTrue(forward < rotation(REAR, true, true));
    }

    @Test public void independentGatesAndInvalidMeasurement() {
        assertFalse(Approval.configured(new Calibration()).usable());
        Approval a = fixture();
        assertTrue(a.usable());
        a.count = 2;
        assertFalse(a.usable());
        a.count = 4;
        a.parkMs = 0;
        assertFalse(a.usable());
        assertEquals(ABORT, new SafeMission(a, DryRoute.measuredScale(0, 400), 1).stage);
    }

    static class Run {
        long now = 1_000_000_000L;
        double l, r, dl, dr, yaw;
        double ticksPerStep = 20, slewPerStep = 1;
        final SafeMission m;
        String id = "RED SCORING", fault = "";
        boolean ready = true;
        long age;
        double y = .88, x;
        int mismatch;
        Stage previous;
        Run() { this(fixture(), .0008); }
        Run(Approval profile, double scale) {
            m = new SafeMission(profile, scale, now);
        }
        void step() {
            int left = (int)Math.round(l);
            now += 20_000_000L;
            TargetObservation t = id == null ? TargetObservation.NONE
                    : TargetObservation.camera(id, y, 0, 0, now - age, 80, x, y, 0, 0);
            previous = m.stage;
            m.step(now, new int[]{left, (int)Math.round(r), left + mismatch}, yaw, t, ready, fault);
            WheelSpeeds w = m.output;
            AutoDrive.check(w);
            if (m.feed) {
                assertEquals(AIM, m.stage);
                assertSame(WheelSpeeds.STOP, w);
                assertTrue(ready);
                assertEquals("RED SCORING", id);
            }
            dl += Math.max(-slewPerStep, Math.min(slewPerStep, w.frontLeft * ticksPerStep - dl));
            dr += Math.max(-slewPerStep, Math.min(slewPerStep, w.frontRight * ticksPerStep - dr));
            l += dl;
            r += dr;
            yaw += (dr - dl) / 1020;
        }
        void until(Stage stage) {
            while (!m.done() && m.stage != stage) step();
            assertEquals(previous + " " + m.reason + " ms=" + m.elapsed(now)
                    + " error=" + m.route.error + " heading=" + m.route.heading, stage, m.stage);
        }
        void parked() {
            until(COMPLETE);
            assertEquals(3, m.route.path);
            assertTrue(m.route.error <= 40 * m.route.scale);
            assertEquals(111.1808, Math.toDegrees(m.route.heading), 3);
            assertFalse(m.feed);
            assertSame(WheelSpeeds.STOP, m.output);
        }
    }

    @Test public void driveAndLive() {
        Run drive = new Run(new Approval(), .0008);
        drive.parked();
        assertEquals(0, drive.m.attempts);
        Run live = new Run();
        live.parked();
        assertEquals(4, live.m.pulses);
        assertEquals(4, live.m.attempts);
    }

    @Test public void routeSettlesWithHigherWheelSpeedAndBothCoastEstimates() {
        // Plant sensitivity test. No change to the robot's stored distance scale.
        for (double decel : new double[]{2237, 2991}) {
            Run run = new Run(new Approval(), .0008);
            run.ticksPerStep = 1675 * .02;
            run.slewPerStep = decel * .02 * .02;
            run.parked();
        }
    }

    @Test public void optionalFailuresParkWithoutFeed() {
        for (int i = 0; i < 5; i++) {
            Run run = new Run();
            if (i == 0) run.id = null;
            if (i == 1) run.id = "RED AUDIENCE";
            if (i == 2) run.age = 200_000_000L;
            if (i == 3) run.y = 1.4;
            if (i == 4) run.ready = false;
            run.parked();
            assertEquals(0, run.m.attempts);
        }
    }

    @Test public void reserveAndInterruptedPulse() {
        Run run = new Run();
        run.until(AIM);
        run.m.profile.parkMs = BUDGET - run.m.elapsed(run.now) - 200;
        run.parked();
        assertEquals(0, run.m.attempts);
        run = new Run();
        while (!run.m.done() && !run.m.feed) run.step();
        assertTrue(run.m.feed);
        run.ready = false;
        run.parked();
        assertEquals(1, run.m.attempts);
        assertEquals("PARTIAL", run.m.scoring);
    }

    @Test public void interruptedVisionTurnSettlesBeforeDeparture() {
        Run run = new Run();
        run.until(AIM);
        while (run.m.stage == AIM && run.m.output == WheelSpeeds.STOP) {
            run.now += 20_000_000L;
            int left = (int)Math.round(run.l);
            run.m.step(run.now, new int[]{left, (int)Math.round(run.r), left}, run.yaw,
                    TargetObservation.camera("RED SCORING", .9, .12, 0, run.now, 80,
                            -.12, .88, 0, 0), true, "");
        }
        assertEquals(AIM, run.m.stage);
        run.yaw += .004;
        run.l -= 2;
        run.r += 2;
        run.id = null;
        run.step();
        assertEquals(SETTLE, run.m.stage);
        assertSame(WheelSpeeds.STOP, run.m.output);
        run.parked();
        assertEquals(0, run.m.attempts);
    }

    @Test public void lostTagDuringFeedAndShaftFaultHaveDifferentOutcomes() {
        for (boolean hardwareFault : new boolean[]{false, true}) {
            Run run = new Run();
            while (!run.m.done() && run.m.pulses == 0) run.step();
            assertEquals(1, run.m.pulses);
            if (hardwareFault) run.fault = "Shaft overspeed";
            else run.id = null;
            run.step();
            assertFalse(run.m.feed);
            if (hardwareFault) assertEquals(ABORT, run.m.stage);
            else run.parked();
            assertEquals("PARTIAL", run.m.scoring);
        }
    }

    @Test public void criticalFaultsLatchZero() {
        for (int i = 0; i < 5; i++) {
            Run run = new Run();
            run.until(i == 0 ? REAR_TURN : AIM);
            if (i == 0) run.mismatch = 50;
            if (i == 1) run.yaw = Double.NaN;
            if (i == 2) run.fault = "Motor disabled";
            if (i == 3) run.now += 29_000_000_000L;
            if (i == 4) run.l += 200;
            run.step();
            run.step();
            assertEquals(ABORT, run.m.stage);
            assertSame(WheelSpeeds.STOP, run.m.output);
            assertFalse(run.m.feed);
        }
    }

    @Test public void missingParametersDoNotInterruptPivotOrPark() {
        Run run = new Run(new Approval(), .265 / 387.75);
        run.until(REAR_TURN);
        double initial = run.l;
        while (run.m.stage == REAR_TURN) {
            // Simulated RL response proportional to the observed 47 vs 96 ticks.
            run.mismatch = (int)Math.round((initial - run.l) * 49 / 96);
            run.step();
        }
        assertTrue(Math.abs(run.mismatch) > 60);
        assertEquals(run.m.reason, AIM, run.m.stage);
        while (!run.m.done()) {
            assertFalse(run.m.prepareShooter(run.now));
            run.step();
        }
        run.parked();
        assertEquals(0, run.m.attempts);
        assertTrue(run.m.reason.contains("No verified"));
    }

    @Test public void verifiedPreloadDoesNotNeedOperatorControls() {
        Calibration c = new Calibration();
        c.aimVerified = true;
        c.aimOffsetRad = 0;
        c.minRangeMeters = .9;
        c.maxRangeMeters = 1.1;
        c.pulseMs = 120;
        c.gapMs = 160;
        Run run = new Run(Approval.configured(c), .265 / 387.75);
        run.parked();
        assertEquals(4, run.m.pulses);
    }

    @Test public void storedProfileRequiresCorrectScaleAndVerifiedTiming() {
        String record = "0.0008 4 0.95 1.05 15000 100 0 100 200 100 200 100 200";
        assertFalse(Approval.read(record, .265 / 387.75).valid());
        assertFalse(Approval.read(record + " 0", .0008).valid());
        Approval a = Approval.read(record, .0008);
        assertFalse(a.usable());
        a.accepted = true;
        assertTrue(a.usable());
        a.gaps[2] = 0;
        assertFalse(a.usable());
    }

    @Test public void pivotScrubDoesNotExcuseTranslationOrDeadRearEncoder() {
        for (boolean stall : new boolean[]{false, true}) {
            Run run = new Run(new Approval(), .265 / 387.75);
            run.until(REAR_TURN);
            double initial = run.l;
            while (run.m.stage == REAR_TURN) {
                if (stall) run.mismatch = (int)Math.round(initial - run.l);
                else { run.l += 5; run.r += 5; }
                run.step();
            }
            assertEquals(ABORT, run.m.stage);
            assertTrue(run.m.reason, run.m.reason.contains(stall ? "encoder 2" : "front common"));
        }
    }

    @Test public void regulatedScoringWithVisionTurnAndShutdownBeforePark() {
        assertTrue(ShooterSubsystem.approved());
        Approval profile = fixture();
        profile.count = 4;
        profile.parkMs = 15000;
        Run run = new Run(profile, .265 / 387.75);
        ShooterSubsystemTest.Rig rig = ShooterSubsystemTest.Rig.configured();
        double[] power = {0};
        IntakeSubsystem intake = new IntakeSubsystem(v -> power[0] = v,
                Intake.INTAKE_POWER, Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
        boolean spinning = false, turned = false;
        int ms = 0, feedSteps = 0;
        double aimYaw = Double.NaN;
        java.util.EnumSet<Stage> stages = java.util.EnumSet.noneOf(Stage.class);
        while (!run.m.done()) {
            stages.add(run.m.stage);
            if (run.m.prepareShooter(run.now) && !spinning) {
                assertEquals(AIM, run.m.stage);
                rig.shooter.startSafeAuto();
                spinning = true;
            }
            if (spinning) {
                rig.sample(ms += 20, 3400);
                if (ms >= 60) rig.assertSpinning();
            }
            if (run.m.stage == AIM) {
                if (Double.isNaN(aimYaw)) aimYaw = run.yaw + .13;
                double error = aimYaw - run.yaw;
                run.x = -Math.sin(error);
                run.y = Math.cos(error) - .12;
            }
            run.ready = rig.shooter.gate.ready;
            run.fault = rig.shooter.gate.fault;
            run.step();
            if (run.m.stage == AIM && run.m.output.frontLeft != 0) turned = true;
            if (spinning && !run.m.prepareShooter(run.now)) {
                SafeAuto.stopScoring(rig.shooter, intake);
                spinning = false;
            }
            if (spinning) assertTrue(SafeAuto.commandFeed(rig.shooter, intake, run.m.feed));
            if (run.m.feed) {
                feedSteps++;
                assertTrue(turned);
                assertEquals(1, run.m.vision.corrected.rangeMeters, 1e-6);
            }
            assertEquals(run.m.feed ? 1 : 0, power[0], 0);
            rig.assertFeed(run.m.feed);
            if (!spinning) rig.assertStopped();
        }
        run.parked();
        assertTrue(stages.containsAll(java.util.Arrays.asList(P1, REAR_TURN, AIM, DEPART, P2, CORNER, PARK)));
        assertEquals(4, run.m.pulses);
        assertEquals(24, feedSteps);
        assertTrue(run.m.elapsed(run.now) < BUDGET);
    }

    @Test public void fastScrubPassesOnlyDuringPivot() {
        Run run = new Run(new Approval(), .265 / 387.75);
        run.until(REAR_TURN);
        while (run.m.stage == REAR_TURN && Math.abs(run.m.output.frontLeft) < .2) run.step();
        assertEquals(REAR_TURN, run.m.stage);
        int sign = run.m.output.frontLeft > 0 ? 1 : -1;
        run.l += sign * 46;
        run.r -= sign * 46;
        run.mismatch -= sign * 36; // over 1500 dt + 4, each wheel still plausible
        run.yaw -= sign * .075;
        run.step();
        assertEquals(run.m.reason, REAR_TURN, run.m.stage);
        run.mismatch -= sign * 52;
        run.step();
        assertEquals(ABORT, run.m.stage);
        assertSame(WheelSpeeds.STOP, run.m.output);
    }
}
