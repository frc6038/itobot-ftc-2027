package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Mode.*;
import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.junit.Assert.*;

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
                                                                        c.deployUpVerified = true;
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
        c.amplitudeIn = .6;
        c.deployMs = 300;
        c.retractMs = 400;
        c.feedMs = 500;
        c.parkMs = 3000;
        c.remainingCycleMs = 15000;
        return c;
    }

    final Calibration c = fixture();
    final Mission m = new Mission(c, COMPETITION);

    void advance(long t) {
        m.tick(t, true, true, true, "");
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
        p.tick(200, false, false, true, "");
        assertFalse(p.feed);
        assertFalse(p.intake());
        p.tick(300, false, true, false, "");
        assertFalse(p.feed);
        p.tick(500, false, true, true, "");
        assertTrue(p.feed);
        p.tick(899, false, true, true, "");
        assertTrue(p.feed);
        p.tick(900, false, true, true, "");
        assertFalse(p.feed);
        assertEquals(DONE, p.stage);
    }

    @Test
    public void fullRunEntriesAndParkReservation() {
        m.start();
        assertEquals(P1, m.stage);
        advance(100);
        advance(200);
        advance(700);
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
        advance(17600);
        assertTrue(m.feed);
        advance(18100);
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
        advance(4100);
        advance(4600);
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
        advance(1100);
        advance(1600);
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
}
