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
        assertEquals(107.7679, Math.toDegrees(rotation(REAR, true, true)), .001);
        assertTrue(forward > rotation(REAR, true, true));
    }

    @Test public void invalidMeasurementStillAborts() {
        assertEquals(ABORT, new SafeMission(DryRoute.measuredScale(0, 400), 1).stage);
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
        long started = -1;
        Run() { this(.0008); }
        Run(double scale) { m = new SafeMission(scale, now); }
        void step() {
            if (started < 0 && fault.isEmpty() && m.prepareShooter(now)) {
                started = now;
                m.shooterStarted(now);
            }
            int left = (int)Math.round(l);
            now += 20_000_000L;
            TargetObservation t = id == null ? TargetObservation.NONE
                    : TargetObservation.camera(id, y, 0, 0, now - age, 80, x, y, 0, 0);
            previous = m.stage;
            m.step(now, new int[]{left, (int)Math.round(r), left + mismatch}, yaw, t, ready, fault);
            WheelSpeeds w = m.output;
            AutoDrive.check(w);
            if (m.feed) {
                assertEquals(SHOOT, m.stage);
                assertSame(WheelSpeeds.STOP, w);
                assertTrue(ready);
                assertTrue(started >= 0 && now - started >= 2_650_000_000L);
                assertTrue(m.attempts <= 4);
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
            double bearing = Math.toDegrees(m.route.heading) + (m.route.direction < 0 ? 180 : 0);
            assertEquals(111.1808, bearing, 3);
            assertTrue(Math.hypot(m.route.x - 10.9649 * Route.IN,
                    m.route.y - 97.3269 * Route.IN) <= 40 * m.route.scale);
            assertFalse(m.feed);
            assertSame(WheelSpeeds.STOP, m.output);
        }
    }

    @Test public void defaultAutoUsesBoundedFeedAndShorterReverseRoute() {
        Run run = new Run();
        run.parked();
        assertEquals(PRELOAD, run.m.attempts);
        assertEquals(-1, run.m.route.direction);
        assertTrue(run.m.elapsed(run.now) < BUDGET);
    }

    @Test public void routeSettlesWithHigherWheelSpeedAndBothCoastEstimates() {
        // Plant sensitivity test. No change to the robot's stored distance scale.
        for (double decel : new double[]{2237, 2991}) {
            Run run = new Run(.0008);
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
            if (i == 3) run.y = 6;
            if (i == 4) run.ready = false;
            run.parked();
            assertEquals(0, run.m.attempts);
        }
    }

    @Test public void spinTimerIsSingleUseAndOnlyNewPostSpinFramesCanUnlockFeed() {
        Run run = new Run();
        run.until(SPINUP);
        assertFalse(run.m.feed);
        long start = run.now;
        while (run.now - start < 2_580_000_000L) {
            // Repeat the last pre-spin frame across the readiness boundary.
            run.age = Math.max(0, run.now + 20_000_000L - start - 2_480_000_000L);
            run.m.shooterStarted(run.now);
            run.step();
            assertFalse(run.m.feed);
            assertSame(WheelSpeeds.STOP, run.m.output);
        }
        run.age = 0;
        run.until(SHOOT);
        assertTrue(run.m.feed);
        assertTrue(run.now - start >= 2_750_000_000L);
        run.parked();
    }

    @Test public void invalidPostSpinLockAndSpinTimeoutParkWithoutFeeding() {
        for (int kind = 0; kind < 5; kind++) {
            Run run = new Run();
            run.until(SPINUP);
            long start = run.now;
            while (run.now - start < 2_500_000_000L) run.step();
            if (kind == 0) run.id = "RED AUDIENCE";
            if (kind == 1) run.age = 120_000_000L;
            if (kind == 2) run.x = .15;
            if (kind == 3) run.fault = "Shooter I/O";
            if (kind == 4) run.ready = false;
            run.until(DEPART);
            assertEquals(0, run.m.attempts);
            assertFalse(run.m.prepareShooter(run.now));
            assertEquals(kind == 4 ? SPINUP_TIMEOUT_MS : 2520, (run.now - start) / 1_000_000L);
            run.parked();
        }
    }

    @Test public void alignmentAndFeedHaveIndependentCutoffs() {
        Run run = new Run();
        run.until(AIM);
        long start = run.now;
        // Fresh but inconsistent ranges prevent stationary verification.
        for (int i = 0; run.m.stage == AIM; i++) {
            run.y = i % 2 == 0 ? .88 : .98;
            run.step();
        }
        assertEquals("AIM timeout", run.m.reason);
        assertEquals(ALIGN_MS, (run.now - start) / 1_000_000L);
        assertEquals(-1, run.started);
        run.parked();

        run = new Run();
        run.until(SHOOT);
        start = run.now;
        while (run.m.feed) run.step();
        run.ready = false;
        run.until(DEPART);
        assertEquals(1, run.m.attempts);
        assertTrue((run.now - start) / 1_000_000L <= SHOOT_MS);
        assertFalse(run.m.prepareShooter(run.now));
        run.parked();
    }

    @Test public void persistentMotionAfterScoringFailurePreventsDeparture() {
        Run run = new Run();
        run.until(SPINUP);
        run.fault = "Camera lost";
        for (int i = 0; i < 55; i++) {
            run.yaw += i == 0 ? .006 : .003; // Break the quiet window, then keep drifting.
            run.step();
            assertSame(WheelSpeeds.STOP, run.m.output);
        }
        assertEquals(ABORT, run.m.stage);
        assertEquals(-1, run.m.departureMs);
        assertEquals("Unsafe departure: still moving", run.m.reason);
    }

    @Test public void lateApproachReservesParkingBeforeStartingShooter() {
        Run run = new Run();
        // Delay the first drive snapshot, without simulating a loop watchdog failure.
        run.now += 7_000_000_000L;
        run.until(DEPART);
        assertEquals("PARK reserve", run.m.reason);
        assertEquals(-1, run.started);
        assertTrue(run.m.departureMs + parkReserveMs(run.m.route.heading) < BUDGET);
        run.parked();
    }

    @Test public void stopAndDeadlineLatchZeroWhileSpinningOrFeeding() {
        for (Stage stage : new Stage[]{SPINUP, SHOOT}) {
            for (boolean stop : new boolean[]{false, true}) {
                Run run = new Run();
                run.until(stage);
                run.step();
                if (stop) run.m.abort("FTC STOP");
                else run.now += BUDGET * 1_000_000L;
                run.step();
                run.step();
                assertEquals(ABORT, run.m.stage);
                assertEquals(stop ? "FTC STOP" : "Deadline", run.m.reason);
                assertSame(WheelSpeeds.STOP, run.m.output);
                assertFalse(run.m.feed);
                assertFalse(run.m.prepareShooter(run.now));
            }
        }
    }

    @Test public void unreadyAndInterruptedPulse() {
        Run run = new Run();
        run.until(AIM);
        run.ready = false;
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

    @Test public void boundedRearNoiseAllowsVisionLockFeedAndDeparture() {
        Run run = new Run(.265 / 387.75);
        run.until(AIM);
        for (int i = 0; i < 500 && run.m.tracking(); i++) {
            run.mismatch = i % 2 == 0 ? 2 : -2;
            run.step();
        }
        assertEquals(run.m.reason, DEPART, run.m.stage);
        assertEquals(PRELOAD, run.m.pulses);
        assertFalse(run.m.feed);
        run.parked();
    }

    @Test public void sustainedRollRearDriftAndSlowYawBlockSettling() {
        for (int kind = 0; kind < 3; kind++) {
            Run run = new Run(.265 / 387.75);
            run.until(REAR_TURN);
            while (run.m.stage == REAR_TURN && !run.m.motion.braking) run.step();
            for (int i = 0; i < 30; i++) {
                if (kind == 0) { run.l++; run.r++; }
                if (kind == 1) run.mismatch++;
                if (kind == 2) run.yaw += .0008; // Below the old per-loop yaw bound.
                run.step();
                assertEquals(run.m.reason, REAR_TURN, run.m.stage);
                assertSame(WheelSpeeds.STOP, run.m.output);
                assertFalse(run.m.feed);
            }
        }
    }

    @Test public void poweredOrHighRateSamplesResetQuietWindow() {
        MotionPrimitive.PivotRest rest = new MotionPrimitive.PivotRest();
        int[] enc = new int[3];
        assertTrue(rest.moved(enc, 0, 0, .02, WheelSpeeds.STOP));
        assertFalse(rest.moved(enc, 0, 0, .02, WheelSpeeds.STOP));
        assertTrue(rest.moved(enc, 0, 0, .02, AutoDrive.mix(0, .1)));
        assertTrue(rest.moved(enc, .0049, .0049, .02, WheelSpeeds.STOP));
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
        for (int i = 0; i < 40 && run.m.stage == SETTLE; i++) {
            run.mismatch = i % 2;
            run.step();
        }
        assertEquals(DEPART, run.m.stage);
        run.parked();
        assertEquals(0, run.m.attempts);
    }

    @Test public void lostTagAndShaftFaultStopFeedThenPark() {
        for (boolean hardwareFault : new boolean[]{false, true}) {
            Run run = new Run();
            while (!run.m.done() && !run.m.feed) run.step();
            assertTrue(run.m.feed);
            if (hardwareFault) run.fault = "Shaft overspeed";
            else run.id = null;
            run.step();
            assertFalse(run.m.feed);
            run.parked();
            assertEquals("PARTIAL", run.m.scoring);
        }
    }

    @Test public void reverseLegStillRejectsWrongWayAndOutOfBoundsCorrections() {
        Run run = new Run();
        run.until(P2);
        while (!run.m.done() && run.m.output.frontLeft == 0) run.step();
        assertTrue(run.m.output.frontLeft < 0 && run.m.output.frontRight < 0);
        run.l += 10;
        run.r += 10;
        run.step();
        assertEquals(ABORT, run.m.stage);
        assertEquals("Reversed encoder", run.m.reason);
        assertSame(WheelSpeeds.STOP, run.m.output);

        DryRoute route = new DryRoute(.265 / 387.75);
        route.x = POINTS[1].getX() * Route.IN + .2;
        route.y = POINTS[1].getY() * Route.IN;
        route.advance();
        route.monitorPivot(false);
        assertEquals("Waypoint correction limit", route.fault);
    }

    @Test public void criticalFaultsLatchZero() {
        for (int i = 0; i < 5; i++) {
            Run run = new Run();
            run.until(i == 0 ? REAR_TURN : AIM);
            if (i == 0) run.mismatch = 50;
            if (i == 1) run.yaw = Double.NaN;
            if (i == 2) run.yaw += 1;
            if (i == 3) run.now += 29_000_000_000L;
            if (i == 4) run.l += 200;
            run.step();
            run.step();
            assertEquals(ABORT, run.m.stage);
            assertSame(WheelSpeeds.STOP, run.m.output);
            assertFalse(run.m.feed);
        }
    }

    @Test public void shooterStartupFaultDoesNotInterruptPivotOrPark() {
        Run run = new Run(.265 / 387.75);
        run.until(REAR_TURN);
        double initial = run.l;
        run.fault = "Invalid/reversed right encoder";
        while (run.m.stage == REAR_TURN) {
            // Simulated RL response proportional to the observed 47 vs 96 ticks.
            run.mismatch = (int)Math.round((initial - run.l) * 49 / 96);
            run.step();
        }
        assertTrue(Math.abs(run.mismatch) > 60);
        assertEquals(run.m.reason, AIM, run.m.stage);
        run.parked();
        assertEquals(0, run.m.attempts);
        assertEquals(run.fault, run.m.reason);
    }

    @Test public void visionTravelLimitSettlesAndReplansFromActualHeading() {
        Run run = new Run(.265 / 387.75);
        run.until(AIM);
        // Camera tracking ends while rotating, with additional coast beyond 38 degrees.
        for (int i = 0; i < 14; i++) {
            run.yaw -= .055;
            run.l += 25;
            run.r -= 25;
            run.step();
        }
        assertEquals(SETTLE, run.m.stage);
        run.parked();
        assertEquals("Vision heading limit", run.m.reason);
        assertEquals(0, run.m.attempts);
    }

    @Test public void departureAcceptsRecordedSettledResidualButRejectsLargerError() {
        for (double residual : new double[]{3.0881243896484136, 5}) {
            Run run = new Run(.265 / 387.75);
            run.fault = "Skip scoring";
            run.until(DEPART);
            double goal = Math.atan2(POINTS[2].getY() * Route.IN - run.m.route.y,
                    POINTS[2].getX() * Route.IN - run.m.route.x) - Math.PI;
            // Simulate a small rebound after both the main turn and the trim.
            boolean moving = false;
            int stops = 0;
            while (run.m.stage == DEPART) {
                run.step();
                if (run.m.output.frontLeft != 0) moving = true;
                else if (moving) {
                    moving = false;
                    stops++;
                    run.yaw -= (run.dr - run.dl) / 1020;
                    run.dl = run.dr = 0;
                    run.yaw += org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians(
                            goal - Math.toRadians(residual) - run.m.route.heading);
                }
            }
            assertTrue(stops >= 2);
            assertEquals(residual, Math.toDegrees(goal - run.m.route.heading), 1e-6);
            if (residual < 4) {
                assertEquals(run.m.reason, P2, run.m.stage);
                run.parked();
            } else assertEquals(ABORT, run.m.stage);
        }
    }

    @Test public void pivotScrubDoesNotExcuseTranslationOrDeadRearEncoder() {
        for (boolean stall : new boolean[]{false, true}) {
            Run run = new Run(.265 / 387.75);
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
        scoreAndPark(false);
    }

    @Test public void legacyAutoAlignsFeedsAndStopsBeforeParkWithoutVelocity() {
        scoreAndPark(true);
    }

    private void scoreAndPark(boolean legacy) {
        Run run = new Run(.265 / 387.75);
        ShooterSubsystemTest.Rig rig = ShooterSubsystemTest.Rig.configured();
        double[] power = {0};
        IntakeSubsystem intake = new IntakeSubsystem(v -> power[0] = v,
                Intake.INTAKE_POWER, Intake.OUTTAKE_POWER, Intake.TRIGGER_DEADBAND);
        boolean spinning = false, turned = false;
        int ms = 0, feedSteps = 0, starts = 0;
        double aimYaw = Double.NaN;
        java.util.EnumSet<Stage> stages = java.util.EnumSet.noneOf(Stage.class);
        while (!run.m.done()) {
            stages.add(run.m.stage);
            if (run.m.stage == P1 || run.m.stage == REAR_TURN || run.m.stage == AIM)
                rig.assertStopped();
            if (run.m.prepareShooter(run.now) && !spinning) {
                assertEquals(SPINUP, run.m.stage);
                assertEquals(VisionCross.State.COMPLETE, run.m.vision.state);
                assertSame(WheelSpeeds.STOP, run.m.output);
                assertEquals(1, ++starts);
                if (legacy) {
                    rig.shooter.startLegacyAuto();
                    assertTrue(rig.shooter.autoStatus().contains("shooterLeft=0.9 shooterRight=0.9 "));
                } else rig.shooter.startSafeAuto();
                spinning = true;
            }
            if (spinning) {
                rig.sample(ms += 20, legacy ? 0 : 3400);
                if (ms >= 60) rig.assertSpinning();
            }
            if (run.m.tracking()) {
                if (Double.isNaN(aimYaw)) aimYaw = run.yaw + .13;
                double error = aimYaw - run.yaw;
                run.x = -Math.sin(error);
                run.y = Math.cos(error) - .12;
            }
            run.ready = rig.shooter.readyToFeed();
            run.fault = rig.shooter.gate.fault;
            run.step();
            if (run.m.stage == AIM && run.m.output.frontLeft != 0) turned = true;
            if (spinning && !run.m.prepareShooter(run.now)) {
                SafeAuto.stopScoring(rig.shooter, intake);
                spinning = false;
            }
            if (spinning) assertTrue(SafeAuto.commandFeed(rig.shooter, intake, run.m.feed));
            if (run.m.feed) {
                if (legacy) assertTrue(ms >= 2500);
                feedSteps++;
                assertTrue(turned);
                assertEquals(1, run.m.vision.corrected.rangeMeters, 1e-6);
            }
            assertEquals(run.m.feed ? 1 : 0, power[0], 0);
            rig.assertFeed(run.m.feed);
            if (!spinning) rig.assertStopped();
        }
        run.parked();
        assertTrue(stages.containsAll(java.util.Arrays.asList(P1, REAR_TURN, AIM, SPINUP, SHOOT, DEPART, P2, CORNER, PARK)));
        assertEquals(1, starts);
        assertTrue(feedSteps > 0 && feedSteps * 20 <= SHOOT_MS);
        assertEquals(PRELOAD, run.m.attempts);
        assertTrue(run.m.elapsed(run.now) < BUDGET);
    }

    @Test public void fastScrubPassesOnlyDuringPivot() {
        Run run = new Run(.265 / 387.75);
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
