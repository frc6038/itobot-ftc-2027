package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.math.AngleMath.normalizeRadians;
import static org.junit.Assert.*;

import java.util.EnumSet;
import org.firstinspires.ftc.teamcode.drive.AutoDrive;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.vision.TargetObservation;
import org.junit.Test;

public class CompetitionIntegrationTest {
    @Test public void rearRaysMatchOriginalAimWithoutChangingTravel() {
        for (int i : new int[]{1, 6}) {
            double aim = Route.shootingHeading(i);
            assertEquals(i == 1 ? -90.5669 : 90.9844, Math.toDegrees(aim), 1e-8);
            assertEquals(i == 1 ? 89.4331 : -89.0156,
                    Math.toDegrees(normalizeRadians(Route.RED[i].getHeading())), 1e-8);
            // Intersection of the two drawn forward rays, not an absolute tag pose.
            double ray = Math.atan2(57.3531434 - Route.RED[i].getY(), 57.5346432 - Route.RED[i].getX());
            assertEquals(0, normalizeRadians(aim + Math.PI - ray), 1e-7);
        }
        assertThrows(IllegalArgumentException.class, () -> Route.shootingHeading(4));
    }

    @Test public void envelopesAndRehearsalNeverEnableMechanisms() {
        Calibration c = MissionTest.fixture();
        assertFalse(c.mayArm(Mission.Mode.REHEARSAL, true, true, true));
        c.rehearsalApproved = true;
        assertTrue(c.mayArm(Mission.Mode.REHEARSAL, false, false, false));
        assertFalse(c.mayArm(Mission.Mode.COMPETITION, true, true, true));
        assertFalse(c.mayArm(Mission.Mode.FLOWER, true, true, true));
        c.freeRadiusP1In = c.pivotRadiusIn + c.connectionIn;
        assertFalse(c.permitted(Mission.Mode.REHEARSAL));
        c.freeRadiusP1In = 15;
        c.freeRadiusP6In = Double.NaN;
        assertFalse(c.permitted(Mission.Mode.COMPETITION));
        c.freeRadiusP6In = 15;
        c.localizationVerified = false;
        assertFalse(c.permitted(Mission.Mode.REHEARSAL));
    }

    @Test public void cannotRaiseLiftBeforeMeasuredReverseClearance() {
        Calibration c = MissionTest.fixture();
        Navigation n = new Navigation(c, Mission.Mode.FLOWER);
        double h = Math.PI - Route.RED[2].getHeading();
        n.sample(1, 0, new int[3]);
        n.sample(100000001, h, new int[3]);
        n.sample(200000001, h, new int[]{149,149,149});
        n.sample(300000001, h, new int[]{149,149,149});
        n.enter(RETRACT);
        assertEquals("Unsafe lift transition", n.fault);
        assertSame(WheelSpeeds.STOP, n.output);
    }

    @Test public void scoringOffsetAndRearTranslationAreEachAppliedOnce() {
        Calibration c = MissionTest.fixture();
        VisionCross v = new VisionCross(0, VisionCross.Frame.CAMERA, null, null, 0);
        int[] counts = new int[3];
        v.beginAlignment(1, counts, 0, c.aimOffsetRad);
        double x = -2 * Math.sin(c.aimOffsetRad), y = 2 * Math.cos(c.aimOffsetRad) - .12;
        for (long now = 20_000_000; now < 500_000_000 && !v.done(); now += 20_000_000) {
            TargetObservation t = TargetObservation.camera("RED SCORING", Math.hypot(x,y),
                    Math.atan2(-x,y), 0, now, 75, x,y,0,0);
            assertSame(WheelSpeeds.STOP, v.fineAlignment(now, counts, 0, t));
        }
        assertEquals(VisionCross.State.COMPLETE, v.state);
        assertEquals(2, v.corrected.rangeMeters, 1e-9);
        assertEquals(c.aimOffsetRad, v.corrected.bearingRadians, 1e-9);
    }

    // Synthetic differential plant. None of these speeds or dimensions are hardware calibration.
    private void run(Mission.Mode mode, int armDelayMs) {
        Calibration c = MissionTest.fixture();
        c.forwardMps = c.reverseMps = 1.8;
        c.accel = c.decel = 6;
        c.turnRate = 3.5;
        c.approach = .07;
        c.positionTolerance = 1;
        c.headingTolerance = Math.toRadians(3);
        c.rearTurnMs = 3100;
        c.parkMs = 4500;
        c.remainingCycleMs = 13000;
        c.aimOffsetRad = 0;
        c.rehearsalApproved = true;
        Mission m = new Mission(c, mode);
        Navigation nav = new Navigation(c, mode);
        ShotLock lock = new ShotLock(c);
        EnumSet<Mission.Stage> seen = EnumSet.noneOf(Mission.Stage.class);
        double l = 0, r = 0, yaw = 0;
        int pulses = 0;
        boolean down = false;
        m.start();
        m.entered = armDelayMs;
        nav.sample(armDelayMs * 1000000L, 0, new int[3]);
        nav.enter(m.stage);
        for (int ms = armDelayMs + 20; ms <= 29000 && m.stage != DONE; ms += 20) {
            long ns = ms * 1000000L;
            int a = (int)Math.round(l), b = (int)Math.round(r);
            nav.sample(ns, normalizeRadians(yaw), new int[]{a,b,a});
            boolean aligned = false, arrived = false;
            Mission.Stage stage = m.stage;
            seen.add(stage);
            if (stage == FIRST || stage == SECOND) {
                assertEquals(0, normalizeRadians(nav.heading - Route.shootingHeading(stage == FIRST ? 1 : 6)),
                        Math.toRadians(3));
                aligned = nav.aim(TargetObservation.camera("RED SCORING", 1.88, 0, 0, ns,
                        100, 0, 1.88, 0, 0), lock, ns);
            } else arrived = nav.compute(stage, ms - m.entered, 0, false);
            boolean feeding = m.feed;
            m.tick(ms, arrived, aligned, true, nav.fault);
            if (!feeding && m.feed) pulses++;
            if (feeding && !m.feed) lock.reset();
            if (m.feed) assertTrue(aligned && (stage == FIRST || stage == SECOND));
            if (mode == Mission.Mode.REHEARSAL) assertFalse(m.intake() || m.feed);
            if (m.entry) {
                if (m.stage == DEPLOY) down = true;
                if (m.stage == RETRACT) {
                    assertEquals(RETREAT, stage);
                    assertTrue(nav.still() && nav.actual.getX() >= Route.RED[3].getX() + c.clearanceIn);
                    down = false;
                }
                lock.reset();
                double x = nav.actual.getX(), y = nav.actual.getY(), h = nav.heading;
                nav.enter(m.stage);
                assertEquals(x, nav.actual.getX(), 0);
                assertEquals(y, nav.actual.getY(), 0);
                assertEquals(h, nav.heading, 0);
            }
            assertTrue(stage + " " + ms + " " + m.reason + " " + nav.fault + " " + nav.actual,
                    m.reason.isEmpty() && nav.fault.isEmpty());
            WheelSpeeds w = nav.output;
            AutoDrive.check(w);
            if (m.stage == APPROACH || m.stage == RETREAT) {
                assertTrue(down);
                assertEquals(w.frontLeft, w.frontRight, 0);
                assertTrue(m.stage == RETREAT ? w.frontLeft <= 0 : w.frontLeft >= 0);
            }
            double speed = (w.frontLeft + w.frontRight) / 2 * c.forwardMps / c.pathPower;
            double omega = (w.frontRight - w.frontLeft) / c.trackMeters * c.forwardMps / c.pathPower;
            if (nav.controller().startsWith("IMU")) omega = (w.frontRight - w.frontLeft) * 3;
            l += (speed - omega * c.trackMeters / 2) * .02 / c.forwardMetersPerTick;
            r += (speed + omega * c.trackMeters / 2) * .02 / c.forwardMetersPerTick;
            yaw += omega * .02;
        }
        assertEquals(DONE, m.stage);
        assertTrue(m.elapsed < c.deadline);
        EnumSet<Mission.Stage> expected = EnumSet.complementOf(EnumSet.of(DONE));
        if (armDelayMs > 0) {
            expected.remove(ORIENT_SECOND);
            expected.remove(SECOND);
        }
        assertEquals(expected, seen);
        assertEquals(mode == Mission.Mode.REHEARSAL ? 0 : armDelayMs == 0 ? 8 : 4, pulses);
        assertSame(WheelSpeeds.STOP, nav.output);
    }

    @Test public void competitionFromFirstPoseThroughBothLocksAndParking() { run(Mission.Mode.COMPETITION, 0); }
    @Test public void cameraAndArmDelayConsumesBudgetAndSkipsSecond() { run(Mission.Mode.COMPETITION, 2500); }
    @Test public void rehearsalNeverRequestsIntakeOrFeed() { run(Mission.Mode.REHEARSAL, 0); }
}
