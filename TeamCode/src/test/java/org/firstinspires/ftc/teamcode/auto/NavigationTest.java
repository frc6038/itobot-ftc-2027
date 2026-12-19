package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.auto.Route.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.junit.Test;

public class NavigationTest {
    final Calibration c = MissionTest.fixture();

    @Test
    public void integratesOnlyForwardAtMeasuredHeading() {
        EncoderPose p = new EncoderPose(new Pose2d(0, 0, Math.PI / 2), c);
        p.sample(1, new int[3], 3.13);
        p.sample(100000001, new int[] {100, 100, 100}, 3.13);
        assertEquals(.1, p.getPose().yMeters, 1e-8);
        assertEquals(0, p.getPose().xMeters, 1e-8);
    }

    @Test(expected = UnsupportedOperationException.class)
    public void noWaypointReset() {
        new EncoderPose(Pose2d.ORIGIN, c).setPose(meters(RED[1]));
    }

    @Test
    public void pedroRealPathAndVisionRelease() {
        Navigation n = new Navigation(c, Mission.Mode.PATH);
        n.sample(1000000, 0, new int[4]);
        n.enter(P1);
        assertEquals("", n.fault);
        n.sample(11000000, 0, new int[3]);
        assertFalse(n.compute(P1, 10, 0, false));
        assertTrue(n.output.frontLeft > 0);
        n.enter(FIRST);
        assertEquals(0, n.output.frontLeft, 0);
        n.compute(FIRST, 20, .1, false);
        assertEquals(.1, n.output.frontLeft, 0);
        assertEquals(-.1, n.output.frontRight, 0);
        n.sample(101000000, 0, new int[] {10, 10, 10, 10});
        assertEquals(RED[0].getY() + .01 / IN, n.actual.getY(), 1e-8);
        n.enter(P2);
        assertTrue(n.fault.contains("connection"));
        assertFalse(Navigation.connected(c, RED[1], RED[6]));
    }

    @Test
    public void localRetreatNeverTurns() {
        Navigation n = new Navigation(c, Mission.Mode.FLOWER);
        n.sample(1000000, 0, new int[4]);
        n.sample(101000000, Math.PI - RED[2].getHeading(), new int[] {1, -1, 1, -1});
        n.enter(APPROACH);
        n.compute(APPROACH, 100, 0, false);
        assertEquals(c.approach, n.output.frontLeft, 0);
        n.sample(201000000, Math.PI - RED[2].getHeading(), new int[] {149, 149, 149, 149});
        n.enter(RETREAT);
        n.compute(RETREAT, 0, 0, false);
        assertEquals(-c.approach, n.output.frontLeft, 0);
        assertEquals(n.output.frontLeft, n.output.frontRight, 0);
    }

    @Test
    public void allSevenGeometriesAndMeasuredConnections() {
        for (int i = 1; i <= 7; i++) assertTrue(new PedroBridge(path(i, RED[i - 1])).length > 0);
        assertTrue(new PedroBridge(path(4, RED[2].withHeading(Math.PI))).length > 0);
        assertTrue(new PedroBridge(path(6, RED[4])).length > 0);
    }

    @Test
    public void arrivalNeedsMeasuredPositionHeadingAndSettling() {
        PathTest.Trial t = new PathTest.Trial(c, PathTest.TestCase.TURN_90, 0);
        t.tick(0, 0, new int[3]);
        t.tick(100000000, Math.PI / 2, new int[] {-314, 314, -314});
        t.tick(200000000, Math.PI / 2, new int[] {-314, 314, -314});
        t.tick(349000000, Math.PI / 2, new int[] {-314, 314, -314});
        assertFalse(t.finished);
        t.tick(350000000, Math.PI / 2, new int[] {-314, 314, -314});
        assertEquals("Settled", t.reason);
    }

    @Test
    public void deployedLiftCannotTurnOrAdvanceOnBadHeading() {
        Navigation n = new Navigation(c, Mission.Mode.FLOWER);
        n.sample(1, 0, new int[4]);
        n.enter(RETREAT);
        assertFalse(n.compute(RETREAT, 0, 0, false));
        assertFalse(n.fault.isEmpty());
        assertEquals(0, n.output.frontRight, 0);
    }

    @Test
    public void singleFrozenWheelInvalidatesMotion() {
        Navigation n = new Navigation(c, Mission.Mode.PATH);
        n.sample(1, 0, new int[4]);
        n.enter(FIRST);
        n.compute(FIRST, 0, .2, false);
        for (int j = 1; j <= 5; j++) n.sample(j * 100000000L + 1, 0, new int[] {0, -j, j, -j});
        assertEquals("Encoder stopped/noisy FL", n.fault);
        assertFalse(n.compute(FIRST, 550, .2, false));
        assertEquals(0, n.output.frontLeft, 0);
    }

    @Test
    public void isolatedParkRequiresP6() {
        c.testPath = PARK;
        Navigation n = new Navigation(c, Mission.Mode.PATH);
        n.sample(1, 0, new int[4]);
        assertEquals(0, n.actual.distanceFrom(RED[6]), 1e-8);
        n.enter(PARK);
        assertEquals("", n.fault);
        Mission m = new Mission(c, Mission.Mode.PATH);
        m.start();
        assertEquals(PARK, m.stage);
        m.tick(200, true, false, false, "");
        assertEquals(DONE, m.stage);
    }

    @Test
    public void releaseCannotBeBypassedAndVisionMotionSurvivesPathEntry() {
        Navigation n = new Navigation(c, Mission.Mode.COMPETITION);
        n.sample(0, 0, new int[4]);
        n.enter(P1);
        n.sample(10000000, 0, new int[3]);
        n.compute(P1, 10, 0, false);
        n.sample(200000000, 0, new int[] {542, 530, 530, 542});
        n.enter(FIRST);
        n.compute(FIRST, 0, .2, false);
        n.sample(300000000, -.05, new int[] {560, 528, 528, 560});
        double x = n.actual.getX(), y = n.actual.getY();
        assertTrue(n.actual.distanceFrom(RED[1]) > .2);
        n.enter(P2);
        assertEquals("", n.fault);
        assertEquals(x, n.actual.getX(), 0);
        assertEquals(y, n.actual.getY(), 0);
        assertEquals(Math.PI / 2 - .05, n.heading, 1e-9);
        assertFalse(n.compute(FIRST, 10, .4, false));
        assertTrue(n.fault.contains("owner"));
        assertSame(org.firstinspires.ftc.teamcode.drive.WheelSpeeds.STOP, n.output);
    }

    @Test
    public void invalidSamplesAndClockLatchOff() {
        for (int[] bad : new int[][] {null, new int[2], new int[] {10000, 0, 0, 0}}) {
            Navigation n = new Navigation(c, Mission.Mode.PATH);
            n.sample(0, 0, new int[4]);
            n.sample(100000000, 0, bad);
            assertFalse(n.fault.isEmpty());
        }
        Navigation n = new Navigation(c, Mission.Mode.PATH);
        n.sample(0, 0, new int[4]);
        n.sample(0, 0, new int[4]);
        assertFalse(n.fault.isEmpty());
    }

    @Test
    public void retreatNeedsClearanceAndSettledReturnToP2() {
        Navigation n = new Navigation(c, Mission.Mode.FLOWER);
        double yaw = Math.PI - RED[2].getHeading();
        n.sample(1, 0, new int[4]);
        n.sample(100000001, yaw, new int[4]);
        n.enter(APPROACH);
        n.sample(200000001, yaw, new int[] {149, 149, 149, 149});
        n.enter(RETREAT);
        n.sample(300000001, yaw, new int[] {20, 20, 20, 20});
        assertFalse(n.compute(RETREAT, 100, 0, false));
        assertEquals(-c.approach, n.output.frontLeft, 0);
        n.sample(400000001, yaw, new int[4]);
        assertFalse(n.compute(RETREAT, 200, 0, false));
        n.sample(500000001, yaw, new int[4]);
        assertFalse(n.compute(RETREAT, 300, 0, false));
        n.sample(650000001, yaw, new int[4]);
        assertTrue(n.compute(RETREAT, 450, 0, false));
        n.enter(RETRACT);
        n.sample(750000001, yaw, new int[] {30, 30, 30, 30});
        n.compute(RETRACT, 100, 0, false);
        assertTrue(n.fault.contains("lift"));
    }

    @Test
    public void allSweepCommandsRejected() {
        for (Mission.Stage stage : new Mission.Stage[] {LEFT, RIGHT, CENTER}) {
            Navigation n = new Navigation(c, Mission.Mode.FLOWER);
            n.sample(1, 0, new int[3]);
            n.enter(stage);
            assertFalse(n.compute(stage, 100, 0, false));
            assertTrue(n.fault.contains("prohibited"));
            assertEquals(0, n.output.frontLeft, 0);
        }
    }

    @Test
    public void sustainedReverseFeedbackAndStopRevokeWheelOwnership() {
        Navigation n = new Navigation(c, Mission.Mode.COMPETITION);
        n.sample(0, 0, new int[4]);
        n.enter(FIRST);
        n.compute(FIRST, 0, .2, false);
        for (int i = 1; i <= 5; i++) n.sample(i * 100000000L, 0, new int[] {-i, -i, i, -i});
        assertTrue(n.fault.contains("reversed FL"));
        n.release();
        assertEquals(0, n.output.frontLeft, 0);
    }
}
