package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.SafeMission.*;
import static org.firstinspires.ftc.teamcode.auto.SafeMission.Mode.*;
import static org.firstinspires.ftc.teamcode.auto.SafeMission.Stage.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

public class SafeMissionTest {
    static Approval fixture() {
        Approval a = new Approval();
        a.feederAloneVerified = a.forwardRouteVerified = a.scoringVerified = true;
        Calibration c = a.c;
        c.aimVerified = c.parkingVerified = true;
        c.aimOffsetRad = 0;
        c.minRangeMeters = .95;
        c.maxRangeMeters = 1.05;
        c.pulseMs = 120;
        c.gapMs = 160;
        c.parkMs = 17000;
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
        Approval a = new Approval();
        assertEquals("", a.veto(DRIVE, 0, false));
        assertFalse(a.veto(ACCEPT, 1, true).isEmpty());
        assertEquals(ABORT, new SafeMission(AUTO, a, 1, true, .0008, 1).stage);
        a = fixture();
        assertEquals("", a.veto(AUTO, 4, true));
        assertFalse(a.veto(AUTO, 0, true).isEmpty());
        assertFalse(a.veto(AUTO, 5, true).isEmpty());
        assertFalse(a.veto(AUTO, 2, false).isEmpty());
        a.c.parkMs = 0;
        assertFalse(a.veto(AUTO, 1, true).isEmpty());
        assertEquals("", a.veto(ACCEPT, 1, true));
        assertEquals(ABORT, new SafeMission(DRIVE, a, 0, false,
                DryRoute.measuredScale(0, 400), 1).stage);
    }

    static class Run {
        long now = 1_000_000_000L;
        double l, r, dl, dr, yaw;
        double ticksPerStep = 20, slewPerStep = 1;
        final SafeMission m;
        String id = "RED SCORING", fault = "";
        boolean ready = true;
        long age;
        double y = .88;
        int mismatch;
        Stage previous;
        Run(Mode mode) {
            m = new SafeMission(mode, fixture(), mode == DRIVE ? 0 : 2, true,
                    DryRoute.measuredScale(320, 400), now);
        }
        void step() {
            int left = (int)Math.round(l);
            now += 20_000_000L;
            TargetObservation t = id == null ? TargetObservation.NONE
                    : TargetObservation.camera(id, y, 0, 0, now - age, 80, 0, y, 0, 0);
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

    @Test public void driveAndLiveAndStationaryAcceptance() {
        Run drive = new Run(DRIVE);
        drive.parked();
        assertEquals(0, drive.m.attempts);
        Run live = new Run(AUTO);
        live.parked();
        assertEquals(2, live.m.pulses);
        assertEquals(2, live.m.attempts);
        Run accept = new Run(ACCEPT);
        accept.until(COMPLETE);
        assertEquals(1, accept.m.route.path);
        assertEquals(2, accept.m.pulses);
    }

    @Test public void routeSettlesWithHigherWheelSpeedAndBothCoastEstimates() {
        // Plant sensitivity test. No change to the robot's stored distance scale.
        for (double decel : new double[]{2237, 2991}) {
            Run run = new Run(DRIVE);
            run.ticksPerStep = 1675 * .02;
            run.slewPerStep = decel * .02 * .02;
            run.parked();
        }
    }

    @Test public void optionalFailuresParkWithoutFeed() {
        for (int i = 0; i < 5; i++) {
            Run run = new Run(AUTO);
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
        Run run = new Run(AUTO);
        run.until(AIM);
        run.m.c.parkMs = BUDGET - run.m.elapsed(run.now) - 200;
        run.parked();
        assertEquals(0, run.m.attempts);
        run = new Run(AUTO);
        while (!run.m.done() && !run.m.feed) run.step();
        assertTrue(run.m.feed);
        run.ready = false;
        run.parked();
        assertEquals(1, run.m.attempts);
        assertEquals("PARTIAL", run.m.scoring);
    }

    @Test public void interruptedVisionTurnSettlesBeforeDeparture() {
        Run run = new Run(AUTO);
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
            Run run = new Run(AUTO);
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
            Run run = new Run(AUTO);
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
}
