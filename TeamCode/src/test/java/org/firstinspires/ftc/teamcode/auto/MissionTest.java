package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Mode.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.mechanisms.lift.DualServoLiftTest;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

public class MissionTest {
    static Calibration fixture() {
        Calibration c = new Calibration();
        c.profile = Calibration.Profile.DRIVE_ENCODER_IMU_VISION;
        c.encodersVerified =
                c.pathTestApproved =
                        c.flowerTestApproved =
                                c.capacityLimited =
                                        c.exitVerified =
                                                c.redCompetitionApproved =
                                                        c.parkingVerified =
                                                                c.aimVerified =
                                                                        c.deployDownVerified = true;
        c.forwardMetersPerTick = c.lateralMetersPerTick = .001;
        c.maxTicksPerSecond = 5000;
        c.massKg = 10;
        c.forwardIps = 40;
        c.lateralIps = 30;
        c.forwardDecel = c.lateralDecel = -40;
        c.aimOffsetRad = .1;
        c.minRangeMeters = 1;
        c.maxRangeMeters = 3;
        c.connectionIn = 2;
        c.connectionRad = .2;
        c.clearanceIn = 5;
        c.amplitudeIn = .4;
        c.deployMs = 300;
        c.retractMs = 400;
        c.pulseMs = 50;
        c.gapMs = 150;
        c.parkMs = 3000;
        c.remainingCycleMs = 15000;
        return c;
    }

    final Calibration c = fixture();
    final Mission m = new Mission(c, COMPETITION);

    void advance(long t) {
        m.tick(t, true, true, true, "");
    }

    private void burst(long t) {
        for (int i = 0; i < 4; i++) {
            advance(t + 200 * i);
            assertTrue(m.feed);
            assertEquals(i + 1, m.attempts);
            advance(t + 200 * i + 50);
            assertFalse(m.feed);
        }
        assertTrue(m.inventoryUnknown);
    }

    @Test
    public void locksAndUnknownCapacity() {
        for (Mission.Mode mode : Mission.Mode.values())
            assertFalse(new Calibration().permitted(mode));
        c.capacityLimited = false;
        m.start();
        assertEquals(DONE, m.stage);
        assertTrue(c.permitted(PRELOAD));
        c.capacityLimited = true;
        c.directP6 = true;
        assertFalse(c.permitted(COMPETITION));
        c.directVerified = true;
        assertTrue(c.permitted(COMPETITION));
        c.deadline = 30000;
        assertFalse(c.permitted(COMPETITION));
    }

    @Test
    public void feedOnlyDuringValidIntervals() {
        Mission p = new Mission(c, PRELOAD);
        p.start();
        assertEquals(FIRST, p.stage);
        p.tick(100, false, true, true, "");
        assertTrue(p.feed);
        p.tick(125, false, false, true, "");
        assertEquals(1, p.interrupted);
        assertTrue(p.inventoryUnknown);
        assertFalse(p.feed);
        assertFalse(p.intake());
        p.tick(300, false, true, false, "");
        assertFalse(p.feed);
        p.tick(500, false, true, true, "");
        assertTrue(p.feed);
        p.tick(520, false, true, false, "");
        assertFalse(p.feed);
        p.tick(669, false, true, true, "");
        assertFalse(p.feed);
        p.tick(670, false, true, true, "");
        assertTrue(p.feed);
        p.tick(720, false, true, true, "");
        p.tick(870, false, true, true, "");
        p.tick(920, false, true, true, "");
        assertEquals(4, p.attempts);
        assertEquals(2, p.interrupted);
        assertFalse(p.feed);
        assertEquals(DONE, p.stage);
    }

    @Test
    public void deploymentDirectionNeedsIndependentOperatorApproval() {
        c.deployDownVerified = false;
        assertFalse(c.mayArm(FLOWER, true, true, true));
        assertFalse(c.mayArm(COMPETITION, true, true, true));
        assertTrue(c.permitted(PRELOAD));
    }

    @Test
    public void liftOutputsHoldDownUntilClearThenSettleUpBeforeP4() {
        DualServoLiftTest.Rig rig = new DualServoLiftTest.Rig();
        rig.lift.confirmHardware();
        rig.lift.startDirect(false, false);
        m.start();
        advance(100);
        burst(110);
        advance(800);
        assertEquals(FACE, m.stage);
        assertFalse(AutoBase.commandLift(m.stage, rig.lift));
        advance(900);
        assertEquals(DEPLOY, m.stage);
        assertTrue(AutoBase.commandLift(m.stage, rig.lift));
        rig.assertOutputs(1, 0);
        long t = 900 + c.deployMs;
        for (Mission.Stage step :
                new Mission.Stage[] {APPROACH, LEFT, RIGHT, CENTER, LEFT, RIGHT, CENTER, RETREAT}) {
            advance(t);
            assertEquals(step, m.stage);
            assertFalse(AutoBase.commandLift(m.stage, rig.lift));
            rig.assertOutputs(1, 0);
            t += 100;
        }
        m.tick(t, false, false, false, "");
        assertEquals(RETREAT, m.stage);
        rig.assertOutputs(1, 0);
        advance(t + 100);
        assertEquals(RETRACT, m.stage);
        assertTrue(AutoBase.commandLift(m.stage, rig.lift));
        rig.assertOutputs(2, 1);
        advance(t + 100 + c.retractMs - 1);
        assertEquals(RETRACT, m.stage);
        advance(t + 100 + c.retractMs);
        assertEquals(P4, m.stage);
        assertFalse(AutoBase.commandLift(m.stage, rig.lift));
        rig.assertOutputs(2, 1);
    }

    @Test
    public void fullRunEntriesAndParkReservation() {
        m.start();
        assertEquals(P1, m.stage);
        advance(100);
        burst(110);
        assertEquals(P2, m.stage);
        advance(800);
        assertEquals(FACE, m.stage);
        advance(900);
        assertEquals(DEPLOY, m.stage);
        assertTrue(m.entry);
        advance(1199);
        assertFalse(m.entry);
        assertFalse(m.intake());
        advance(1200);
        assertEquals(APPROACH, m.stage);
        assertTrue(m.intake());
        for (int t = 1300; t <= 1800; t += 100) {
            advance(t);
            assertTrue(m.intake());
            assertFalse(m.feed);
            assertEquals(Mission.Owner.LOCAL_MANEUVER, m.stage.owner);
        }
        advance(1900);
        assertEquals(RETREAT, m.stage);
        assertEquals(2, m.cycles);
        m.tick(2000, false, false, false, "");
        assertEquals(RETREAT, m.stage);
        advance(2100);
        assertEquals(RETRACT, m.stage);
        assertFalse(m.intake());
        advance(2499);
        assertEquals(RETRACT, m.stage);
        advance(2500);
        assertEquals(P4, m.stage);
        advance(9000);
        advance(13000);
        advance(17500);
        assertEquals(SECOND, m.stage);
        burst(17600);
        assertEquals(PARK, m.stage);
        assertFalse(m.feed);
        advance(19000);
        assertEquals(DONE, m.stage);
    }

    @Test
    public void reserveCutsSecondAtP6() {
        c.parkMs = 4800;
        c.remainingCycleMs = 16000;
        m.start();
        advance(4000);
        burst(4100);
        advance(9000);
        advance(10000);
        advance(10300);
        c.cycles = 0;
        advance(11000);
        advance(12000);
        advance(12400);
        advance(18400);
        advance(21000);
        advance(24000);
        assertEquals(SECOND, m.stage);
        advance(24100);
        advance(24200);
        assertEquals(PARK, m.stage);
        assertFalse(m.feed);
    }

    @Test
    public void noLateDeparture() {
        c.remainingCycleMs = 28000;
        m.start();
        advance(1000);
        burst(1100);
        assertEquals(DONE, m.stage);
    }

    @Test
    public void timeoutDeadlineFaultStop() {
        for (String reason : new String[] {"STOP", "IMU", "Deadline", "Timeout"}) {
            Mission p = new Mission(c, PRELOAD);
            p.start();
            p.tick(100, false, true, true, "");
            if (reason.equals("STOP")) p.abort(reason);
            else if (reason.equals("IMU")) p.tick(110, false, true, true, reason);
            else p.tick(reason.equals("Deadline") ? 29000 : 6000, false, true, true, "");
            assertEquals(DONE, p.stage);
            assertTrue(p.reason.contains(reason));
            assertFalse(p.feed);
            assertFalse(p.intake());
        }
        m.start();
        advance(5000);
        assertEquals(DONE, m.stage);
        assertTrue(m.reason.contains("Timeout"));
    }

    private TargetObservation frame(String name, long ms) {
        return new TargetObservation(true, name, 2, .1, 0, ms * 1000000);
    }

    @Test
    public void lockNeedsDistinctFramesAndReacquires() {
        ShotLock l = new ShotLock(c);
        for (int i = 0; i < 10; i++)
            assertFalse(l.update(frame("RED SCORING", 100), 150000000, true));
        assertFalse(l.update(frame("RED SCORING", 180), 180000000, true));
        assertTrue(l.update(frame("RED SCORING", 260), 260000000, true));
        assertFalse(l.update(frame("RED AUDIENCE", 280), 280000000, true));
        assertFalse(l.update(frame("BLUE AUDIENCE", 300), 300000000, true));
        assertFalse(l.update(frame("RED SCORING", 300), 401000000, true));
        assertFalse(l.update(TargetObservation.NONE, 402000000, true));
    }

    @Test
    public void timedDiagnosticsDoNotAuthorizeCompetitionOrBlindRetraction() {
        c.profile = Calibration.Profile.IMU_VISION_TIMED;
        c.timedVerified = true;
        c.cycles = 0;
        for (Mission.Stage s : Mission.Stage.values())
            if (s.owner == Mission.Owner.PATH_FOLLOWER)
                c.timed.put(s, new Calibration.Leg(0, .1, 200));
        c.timed.put(APPROACH, new Calibration.Leg(0, .1, 200));
        c.timed.put(RETREAT, new Calibration.Leg(0, -.1, 200));
        assertTrue(c.permitted(PATH));
        assertFalse(c.permitted(COMPETITION));
        Mission f = new Mission(c, FLOWER);
        f.start();
        assertEquals(FACE, f.stage);
        for (long ms : new long[] {100, 400, 800, 1200}) f.tick(ms, true, false, false, "");
        assertEquals(DONE, f.stage);
        assertTrue(f.reason.contains("lift held"));
        assertFalse(f.intake());
    }

    @Test
    public void rejectImpossibleOrMissingCalibration() {
        c.pathTestApproved = false;
        assertFalse(c.permitted(COMPETITION));
        c.pathTestApproved = true;
        c.amplitudeIn = .75;
        assertFalse(c.permitted(FLOWER));
        c.cycles = 0;
        c.clearanceIn = 6;
        assertFalse(c.permitted(FLOWER));
        c.clearanceIn = 5;
        c.pulseMs = 1500;
        assertFalse(c.permitted(PRELOAD));
        c.pulseMs = 50;
        c.gapMs = 0;
        assertFalse(c.permitted(PRELOAD));
        c.gapMs = 150;
        c.remainingCycleMs = c.parkMs + 1;
        assertFalse(c.permitted(COMPETITION));
        c.testPath = APPROACH;
        assertFalse(c.permitted(PATH));
    }

    @Test
    public void collectionDeadlineInterruptsSweepAndForcesReverseFirst() {
        Mission f = new Mission(c, FLOWER);
        f.start();
        f.tick(100, true, false, false, "");
        f.tick(400, false, false, false, "");
        f.tick(2300, true, false, false, "");
        assertEquals(LEFT, f.stage);
        f.tick(3400, false, false, false, "");
        assertEquals(RETREAT, f.stage);
        assertTrue(f.intake());
        f.tick(6400, true, false, false, "");
        assertEquals(DONE, f.stage);
        assertTrue(f.reason.contains("Timeout RETREAT"));
        assertFalse(f.intake());
    }

    @Test
    public void optimizedRouteRequiresSeparateApprovalAndStillParks() {
        c.cycles = 0;
        c.directP6 = c.directVerified = true;
        m.start();
        advance(100);
        burst(200);
        advance(1000);
        advance(1100);
        advance(1400);
        advance(1600);
        advance(1800);
        advance(2200);
        assertEquals(P4, m.stage);
        advance(3000);
        assertEquals(P6, m.stage);
        advance(4000);
        m.tick(10000, false, false, true, "");
        assertEquals(PARK, m.stage);
        assertFalse(m.feed);
        assertFalse(m.intake());
        advance(11000);
        assertEquals(DONE, m.stage);
    }

    @Test
    public void stopDeadlineAndClockRegressionAreTerminalForEveryOwner() {
        for (Mission.Stage s : Mission.Stage.values()) {
            if (s == DONE) continue;
            for (String fault : new String[] {"STOP", "clock", "deadline"}) {
                Mission run = new Mission(c, COMPETITION);
                run.start();
                run.tick(25, false, false, false, "");
                run.stage = s;
                run.feed = s == FIRST || s == SECOND;
                if (fault.equals("STOP")) run.abort("STOP");
                else run.tick(fault.equals("clock") ? 24 : c.deadline, true, true, true, "");
                run.tick(c.deadline + 1, true, true, true, "");
                assertEquals(DONE, run.stage);
                assertFalse(run.feed || run.intake());
                assertFalse(run.reason.isEmpty());
            }
        }
    }

    @Test
    public void movingRobotBadRangeAndOutOfOrderFramesBreakLock() {
        for (TargetObservation lost :
                new TargetObservation[] {
                    frame("RED SCORING", 240),
                    new TargetObservation(true, "RED SCORING", .99, .1, 0, 280000000),
                    new TargetObservation(true, "RED SCORING", 2, .1, Double.NaN, 280000000),
                    new TargetObservation(true, "RED SCORING", 2, .4, 0, 280000000),
                    frame("BLUE SCORING", 280),
                    TargetObservation.NONE
                }) {
            ShotLock lock = new ShotLock(c);
            for (int t : new int[] {100, 180, 260})
                assertEquals(t == 260, lock.update(frame("RED SCORING", t), t * 1000000L, true));
            assertFalse(lock.update(lost, 280000000, true));
            assertFalse(lock.update(frame("RED SCORING", 300), 300000000, true));
            assertFalse(lock.update(frame("RED SCORING", 380), 380000000, false));
            assertFalse(lock.update(frame("RED SCORING", 460), 460000000, true));
        }
    }

    @Test
    public void physicalGatesCannotBeSkippedBySoftwareApprovals() {
        for (int mask = 0; mask < 8; mask++) {
            boolean s = (mask & 1) != 0, l = (mask & 2) != 0, i = (mask & 4) != 0;
            assertEquals(s && l && i, c.mayArm(COMPETITION, s, l, i));
            assertEquals(s && i, c.mayArm(PRELOAD, s, l, i));
            assertEquals(l && i, c.mayArm(FLOWER, s, l, i));
            assertTrue(c.mayArm(PATH, s, l, i));
        }
    }
}
