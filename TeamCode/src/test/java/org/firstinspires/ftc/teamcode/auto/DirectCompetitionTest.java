package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.TimedRoute.Phase.*;
import static org.junit.Assert.*;

import java.nio.ByteBuffer;
import java.util.zip.CRC32;
import org.firstinspires.ftc.teamcode.drive.DriveIO;
import org.firstinspires.ftc.teamcode.drive.WheelSpeeds;
import org.firstinspires.ftc.teamcode.mechanisms.intake.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShooterSubsystemTest.Rig;
import org.junit.Test;

public class DirectCompetitionTest {
    private long now;
    private int stops;
    private final DriveIO drive = new DriveIO() {
        public void stop() { stops++; }
        public void setWheelSpeeds(WheelSpeeds w) { fail("Unexpected direct drive write"); }
    };

    @Test public void acceptedTraceAndAllCompetitionRuns() {
        simulate(null); // Original fallback constructor
        for (CompetitionVariant v : CompetitionVariant.values()) simulate(v);
    }

    @Test public void parkStopAndDeadlineWithoutScoringHardware() {
        for (boolean deadline : new boolean[]{false, true}) {
            now = 1000000000L;
            RedDirectShoot.Run run = new RedDirectShoot.Run(CompetitionVariant.BLUE_MIRROR,
                    drive, null, null, () -> now);
            run.step(now, new int[3], 0, false);
            now += 20000000L;
            run.step(now, new int[3], 0, false);
            assertTrue(run.route.wheels.frontLeft < 0);
            if (deadline) {
                now += 29000000000L;
                run.step(now, new int[3], 0, false);
                assertEquals("Deadline", run.route.reason);
            }
            run.stop("FTC STOP");
            assertEquals(ABORT, run.route.phase);
            assertSame(WheelSpeeds.STOP, run.route.wheels);
        }
    }

    private void simulate(CompetitionVariant selection) {
        stops = 0;
        CompetitionVariant v = selection == null ? CompetitionVariant.RED_NORMAL : selection;
        boolean score = v == CompetitionVariant.RED_NORMAL || v == CompetitionVariant.BLUE_NORMAL;
        boolean mirror = v.name().contains("MIRROR");
        assertEquals(score, v.directScoring());
        Rig rig = Rig.configured();
        IntakeSubsystem intake = new IntakeSubsystem(p -> {}, 1, .25, .1);
        now = 1000000000L;
        RedDirectShoot.Run run = selection == null
                ? new RedDirectShoot.Run(drive, rig.shooter, intake, () -> now)
                : new RedDirectShoot.Run(v, drive, score ? rig.shooter : null, score ? intake : null, () -> now);
        VariantRoute route = run.route;
        assertEquals(v.field.heading(270), route.heading, 0);
        assertEquals(score ? SPINUP : DRIVE_P1, route.phase);
        assertEquals(v.field.x(mirror ? 60 : 58.924), v.path.startX, 1e-8);
        assertEquals(v.field.y(7.7911), v.path.startY, 1e-8);
        assertEquals(v.field.flipX ? 133.0351 : 10.9649, v.path.parkX, 1e-8);
        assertEquals(v.field.flipX ? 46.6731 : 97.3269, v.path.parkY, 1e-8);
        boolean departed = false, cornered = false;
        int[] ticks = new int[3];
        double yaw = 3;
        CRC32 trace = new CRC32();
        for (int t = 0; t <= 29000; t += 20, now += 20000000L) {
            rig.sample(t, Double.NaN);
            run.step(now, ticks, yaw, true);
            WheelSpeeds w = route.wheels;
            if (score && t < 9000) {
                assertSame(WheelSpeeds.STOP, w);
                assertEquals(t < 3000 ? SPINUP : FEED, route.phase);
                rig.assertShooterPower(.90);
                rig.assertFeed(t >= 3000);
                assertEquals(t >= 3000 ? 1 : 0, intake.getCommandedPower(), 0);
            } else {
                rig.assertStopped();
                assertEquals(0, intake.getCommandedPower(), 0);
            }
            assertNotEquals(AIM, route.phase);
            assertNotEquals(REAR_TURN, route.phase);
            if (w.frontLeft != 0) {
                if (route.phase == DEPART) {
                    departed = true;
                    assertEquals(!mirror, w.frontRight > 0);
                } else if (route.phase == CORNER) {
                    cornered = true;
                    assertTrue(w.frontRight < 0);
                } else {
                    assertTrue(w.frontLeft < 0 && w.frontRight < 0);
                }
            }
            trace.update(ByteBuffer.allocate(24).putInt(route.phase.ordinal()).putInt(stops)
                    .putInt((int)Math.round(w.frontLeft * 1e6)).putInt((int)Math.round(w.frontRight * 1e6))
                    .putInt((int)Math.round(w.rearLeft * 1e6)).putInt((int)Math.round(w.rearRight * 1e6)).array());
            if (route.done()) break;
            ticks[0] += (int)Math.round(w.frontLeft * 30);
            ticks[1] += (int)Math.round(w.frontRight * 30);
            ticks[2] = ticks[0];
            yaw = Math.IEEEremainder(yaw + (w.frontRight-w.frontLeft)*.013, 2*Math.PI);
        }
        assertEquals(route.reason, COMPLETE, route.phase);
        assertTrue(departed && cornered);
        assertEquals(v.path.heading(PARK), route.heading, 3);
        // 9823aa1, 20 ms simulated samples, wheel powers rounded to 1 ppm.
        if (v == CompetitionVariant.RED_NORMAL) assertEquals(1604605938L, trace.getValue());
    }
}
