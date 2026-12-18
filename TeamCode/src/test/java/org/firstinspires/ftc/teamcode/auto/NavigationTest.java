package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.Mission.Stage.*;
import static org.firstinspires.ftc.teamcode.auto.Route.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.localization.Pose2d;
import org.junit.Test;

public class NavigationTest {
    final Calibration c = MissionTest.fixture();

    @Test
    public void integratesForwardRightReverseAndWrap() {
        EncoderPose p = new EncoderPose(new Pose2d(0, 0, Math.PI / 2), .001, .002, 2000);
        p.sample(1, new int[4], 3.13);
        p.sample(100000001, new int[] {100, 100, 100, 100}, 3.13);
        assertEquals(.1, p.getPose().yMeters, 1e-8);
        p.sample(200000001, new int[] {150, 50, 50, 150}, 3.13);
        assertEquals(.1, p.getPose().xMeters, 1e-8);
        p.sample(300000001, new int[] {50, -50, -50, 50}, -3.13);
        assertTrue(p.valid);
        assertEquals(.023185, p.total, .00001);
        assertEquals(0, p.getPose().yMeters, .0001);
        p.sample(400000001, new int[] {500, -50, -50, 50}, -3.13);
        assertFalse(p.valid);
        p.sample(500000001, new int[4], 0);
        assertFalse(p.valid);
    }

    @Test(expected = UnsupportedOperationException.class)
    public void noWaypointReset() {
        new EncoderPose(Pose2d.ORIGIN, 1, 1, 1).setPose(meters(RED[1]));
    }

    @Test
    public void pedroRealPathAndVisionRelease() {
        Navigation n = new Navigation(c, Mission.Mode.PATH);
        n.sample(1000000, 0, new int[4]);
        n.enter(P1);
        assertEquals("", n.fault);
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
        n.compute(APPROACH, 100, 0, false);
        assertEquals(c.approach, n.output.frontLeft, 0);
        n.sample(201000000, Math.PI - RED[2].getHeading(), new int[] {150, 148, 150, 148});
        n.compute(LEFT, 0, 0, false);
        assertEquals(-c.strafe, n.output.frontLeft, 0);
        n.compute(RETREAT, 0, 0, false);
        assertEquals(-c.approach, n.output.frontLeft, 0);
        assertEquals(n.output.frontLeft, n.output.frontRight, 0);
    }

    @Test
    public void geometryAndTimedNoFictitiousPose() {
        for (int i = 1; i <= 7; i++) assertNotNull(path(i, RED[i - 1]));
        assertNotNull(path(4, RED[2].withHeading(Math.PI)));
        assertNotNull(path(6, RED[4]));
        c.profile = Calibration.Profile.IMU_VISION_TIMED;
        assertFalse(c.permitted(Mission.Mode.PATH));
        c.timedVerified = true;
        c.timed.put(P1, new Calibration.Leg(0, .2, 500));
        assertTrue(c.permitted(Mission.Mode.PATH));
        Navigation n = new Navigation(c, Mission.Mode.PATH);
        n.sample(1, 0, null);
        n.enter(P1);
        assertNull(n.actual);
        assertFalse(n.compute(P1, 100, 0, false));
        assertEquals(.2, n.output.frontLeft, 0);
        assertFalse(n.compute(P1, 600, 0, false));
        assertTrue(n.compute(P1, 750, 0, false));
        n.sample(10001, Double.NaN, null);
        assertFalse(n.fault.isEmpty());
    }

    @Test
    public void arrivalNeedsMeasuredPositionHeadingAndSettling() {
        Navigation n = new Navigation(c, Mission.Mode.PATH);
        n.sample(1, 0, new int[4]);
        // No active follower simulates released/finished. Endpoint still has to match.
        assertFalse(n.compute(P1, 0, 0, false));
        assertFalse(n.compute(P1, 200, 0, false));
        n.actual = RED[1];
        n.heading = 0;
        assertFalse(n.compute(P1, 300, 0, false));
        n.heading = RED[1].getHeading();
        assertFalse(n.compute(P1, 400, 0, false));
        assertTrue(n.compute(P1, 550, 0, false));
    }

    @Test
    public void deployedLiftCannotTurnOrAdvanceOnBadHeading() {
        Navigation n = new Navigation(c, Mission.Mode.FLOWER);
        n.sample(1, 0, new int[4]);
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
        assertEquals("Encoder stopped 0", n.fault);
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
}
