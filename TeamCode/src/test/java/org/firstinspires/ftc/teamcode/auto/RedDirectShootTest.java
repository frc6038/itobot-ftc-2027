package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.junit.Test;

public class RedDirectShootTest {
    private static final long MS = 1_000_000L;
    private final Rig rig = Rig.configured();
    private final IntakeSubsystem intake = new IntakeSubsystem(p -> {}, 1, .25, .1);
    private final int[] ticks = new int[3];
    private double yaw = 3;
    private long now = 1000 * MS;
    private int stops;
    private final DriveIO drive = new DriveIO() {
        public void stop() { stops++; }
        public void setWheelSpeeds(WheelSpeeds w) { fail("Motion during shot"); }
    };
    private final RedDirectShoot.Run run = new RedDirectShoot.Run(drive, rig.shooter, intake, () -> now);
    private final VariantRoute route = run.route;

    private void step(int ms, boolean ready) {
        WheelSpeeds w = route.wheels;
        now += ms*MS;
        ticks[0] += (int)Math.round(w.frontLeft * 30);
        ticks[1] += (int)Math.round(w.frontRight * 30);
        ticks[2] = ticks[0];
        yaw = Math.IEEEremainder(yaw + (w.frontRight-w.frontLeft)*.013, 2*Math.PI);
        rig.sample((int)route.elapsed(now), Double.NaN);
        run.step(now, ticks, yaw, ready);
        if (route.done()) run.stop(route.reason);
    }

    @Test public void startShootsAtRestThenReversesWithoutRearTurn() {
        assertEquals("ITOBOT: RED DIRECT SHOOT", RedDirectShoot.class.getAnnotation(Autonomous.class).name());
        rig.assertStopped();
        assertEquals(270, route.heading, 0);
        List<TimedRoute.Phase> phases = new ArrayList<>();
        for (int t = 0; t <= 9000; t += 20) {
            step(t == 0 ? 0 : 20, true);
            assertSame(WheelSpeeds.STOP, route.wheels);
            assertEquals(1+t/20, stops);
            if (t == 9000) break;
            assertEquals(t < 3000 ? SPINUP : FEED, route.phase);
            assertTrue(rig.shooter.autoStatus().contains("shooterLeft=0.9 shooterRight=0.9"));
            rig.assertFeed(t >= 3000);
            assertEquals(t >= 3000 ? 1 : 0, intake.getCommandedPower(), 0);
        }
        assertEquals(DRIVE_P1, route.phase);
        rig.assertStopped();
        assertEquals(0, intake.getCommandedPower(), 0);
        while (!route.done()) {
            TimedRoute.Phase phase = route.phase;
            if (!phases.contains(phase)) phases.add(phase);
            step(20, true);
            rig.assertStopped();
            assertEquals(0, intake.getCommandedPower(), 0);
            WheelSpeeds w = route.wheels;
            if (w.frontLeft != 0) {
                if (!phase.turn()) assertTrue(w.frontLeft < 0 && w.frontRight < 0);
                else assertEquals(phase == DEPART, w.frontRight > 0);
            }
            if (phase != route.phase) {
                double target = phase == DRIVE_P1 ? 270.5613 : phase.heading;
                assertEquals(target, route.heading, 3);
                if (phase == DRIVE_P1) assertEquals(10620, route.elapsed(now), 20);
            }
        }
        assertEquals(route.reason, COMPLETE, route.phase);
        assertEquals(Arrays.asList(DRIVE_P1, DEPART, DRIVE_P2, CORNER, PARK), phases);
        assertTrue(route.elapsed(now) < 29000);
    }

    @Test public void intakeFaultCutsActiveShot() {
        step(0, true);
        for (int i=0; i<151; i++) step(20, true);
        rig.assertFeed(true);
        step(20, false);
        assertStopped();
    }

    @Test public void shooterOvercurrentPreventsLaunch() {
        rig.simulateShooterOvercurrent();
        step(0, true);
        assertStopped();
    }

    @Test public void stopDuringFeedCannotRestart() {
        step(0, true);
        for (int i=0; i<151; i++) step(20, true);
        rig.assertFeed(true);
        run.stop("FTC STOP");
        assertStopped();
        step(20, true);
        assertStopped();
    }

    @Test public void deadlineStopsOutputs() {
        step(0, true);
        step(29000, true);
        assertEquals("Deadline", route.reason);
        assertStopped();
    }

    @Test public void chassisMotionAbortsInsteadOfDepartingFromWrongPose() {
        step(0, true);
        yaw += Math.toRadians(4);
        step(20, true);
        assertStopped();
    }

    private void assertStopped() {
        assertEquals(ABORT, route.phase);
        assertSame(WheelSpeeds.STOP, route.wheels);
        rig.assertStopped();
        assertEquals(0, intake.getCommandedPower(), 0);
    }
}
